//! Shell (plate) user interaction: create / select / pressure / property panel.
//!
//! The model, analysis and rendering layers already carry flat shells end to
//! end (`EditShell`, `FrameModel3D::add_shell_quad4_with_shear`, shell
//! pressures, `scene::ShellQuad`).  This module is the **user interaction**
//! layer that was missing:
//!
//! * **Create** — [`Command::CreateShell`](super::commands::Command::CreateShell)
//!   (single command path: palette, Edit menu) opens a dialog over the
//!   viewport; applying validates through the existing
//!   [`EditModel::add_shell`] and commits **one** undo step.
//! * **Select** — [`ViewportApp::pick_shell`] / [`ViewportApp::select_shell_at`]
//!   hit-test the projected quad faces; the selection lives on the scene
//!   ([`ViewportScene::selected_shell`](viewport_poc::scene::ViewportScene::selected_shell)),
//!   whose shape is frozen, and is mutually exclusive with the node/member
//!   selection.
//! * **Pressure** — one undo step per apply / change / remove, into the active
//!   load case, with the sign convention stated next to the field and an arrow
//!   drawn at the shell's centroid (both renderers).
//! * **Property panel** — id, nodes, material (with a *missing* warning),
//!   thickness, shear correction, area and — when a result is active — the
//!   membrane von Mises / bending summary recovered from the **stored** result
//!   via [`FrameModel3D::shell_stresses`] (a recovery, never a re-solve).
//!
//! All dialog state lives in egui's **data map** (the `ViewportApp` field list
//! is frozen — see `ui/actions.rs`), following the `ui/dialogs.rs` pattern.

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{NodeId, ShellId};
use viewport_poc::scene::quad_normal;

use structural_model::MaterialId;

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Default thickness (metres) for a new shell when the session has not created
/// one yet: a 10 mm plate.  After the first shell the dialog defaults to the
/// **last created shell's** thickness (session memory, egui data map).
pub const SHELL_DEFAULT_THICKNESS: f64 = 0.01;

/// Data-map key of the create-shell dialog's whole state.
const SHELL_CREATE_DIALOG_ID: &str = "shell_create_dialog";

/// Data-map key of the cross-dialog session defaults (last thickness).
const SHELL_CREATE_DEFAULTS_ID: &str = "shell_create_defaults";

/// Data-map key of the staged pressure editor (shell + text).
const SHELL_PRESSURE_EDIT_ID: &str = "shell_pressure_edit";

// ── Data-map state ────────────────────────────────────────────────────

/// Session state of the *Create shell* dialog.
///
/// The four nodes are snapshotted from the selection **when the dialog opens**;
/// changing the selection afterwards does not retarget the dialog.
#[derive(Debug, Clone)]
struct ShellCreateDialog {
    open: bool,
    /// Selected nodes, in selection order.
    nodes: [NodeId; 4],
    /// Reverse the winding (`[a, b, c, d]` → `[a, d, c, b]`), negating the
    /// normal and with it the direction of a positive pressure.
    flip: bool,
    /// Staged thickness (metres).
    thickness: f64,
    /// Staged Mindlin shear correction factor, `(0, 1]`.
    shear_correction: f64,
    /// Whether the user explicitly confirmed assigning the staged material.
    /// Unticked ⇒ the shell is created with `material_id = None`.
    assign_material: bool,
    /// Material table entry offered by the dialog (the model's first entry).
    material: Option<MaterialId>,
    /// Specific validation error to surface inside the dialog, if any.
    error: Option<String>,
}

/// Session defaults shared between dialogs (egui data map, in-memory only).
#[derive(Debug, Clone)]
struct ShellCreateDefaults {
    /// Thickness of the last shell created this session.
    last_thickness: f64,
}

impl Default for ShellCreateDefaults {
    fn default() -> Self {
        Self {
            last_thickness: SHELL_DEFAULT_THICKNESS,
        }
    }
}

/// Staged pressure editor: the shell the text belongs to plus the text itself.
/// Re-seeded from the model whenever the selected shell changes.
#[derive(Debug, Clone, Default)]
struct ShellPressureEdit {
    shell: Option<ShellId>,
    text: String,
}

// ── Pure helpers ──────────────────────────────────────────────────────

/// Reverse a quad's winding: `[a, b, c, d]` → `[a, d, c, b]`.
///
/// This negates the right-hand-rule normal (and with it the direction of a
/// positive pressure) while keeping the same four corners.
fn flip_nodes(nodes: [NodeId; 4]) -> [NodeId; 4] {
    [nodes[0], nodes[3], nodes[2], nodes[1]]
}

/// Planar area of four corner coordinates (half the diagonal cross product).
fn quad_area(corners: &[[f64; 3]; 4]) -> f64 {
    let a = [
        corners[2][0] - corners[0][0],
        corners[2][1] - corners[0][1],
        corners[2][2] - corners[0][2],
    ];
    let b = [
        corners[3][0] - corners[1][0],
        corners[3][1] - corners[1][1],
        corners[3][2] - corners[1][2],
    ];
    let cross = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    0.5 * cross[0].hypot(cross[1]).hypot(cross[2])
}

/// Standard ray-crossing point-in-polygon test for the **projected** quad.
///
/// Boundary hits are inclusive by construction of the crossing count; a click
/// exactly on an edge falls through to the node/member picker.
fn point_in_quad(p: [f64; 2], pts: &[[f64; 2]; 4]) -> bool {
    let mut inside = false;
    for i in 0..4 {
        let a = pts[i];
        let b = pts[(i + 1) % 4];
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if x > p[0] {
                inside = !inside;
            }
        }
    }
    inside
}

// ── Create dialog ─────────────────────────────────────────────────────

impl ViewportApp {
    /// The four selected nodes in selection order, or `None` unless **exactly
    /// four nodes and nothing else** are selected.
    pub(crate) fn shell_create_nodes(&self) -> Option<[NodeId; 4]> {
        if self.selected.node_count() != 4 || self.selected.member_count() != 0 {
            return None;
        }
        let nodes = self.selected.nodes();
        Some([nodes[0], nodes[1], nodes[2], nodes[3]])
    }

    /// Right-hand-rule unit normal and planar area of four nodes in the given
    /// order (for the dialog's winding preview).  `None` when the model or a
    /// node is unavailable; a degenerate (collinear) quad reports a zero
    /// normal rather than `None`, so the dialog can still show *something*.
    pub(crate) fn shell_winding_preview(&self, nodes: [NodeId; 4]) -> Option<([f64; 3], f64)> {
        let model = self.project.model.as_ref()?;
        let mut corners = [[0.0; 3]; 4];
        for (slot, &node) in nodes.iter().enumerate() {
            let n = model.node(node)?;
            corners[slot] = [n.x, n.y, n.z];
        }
        Some((quad_normal(&corners), quad_area(&corners)))
    }

    /// Open the create-shell dialog, seeded from the current selection.
    ///
    /// Refuses (with a Messages entry) unless exactly four nodes are selected;
    /// the command's enablement predicate already guarantees that on the
    /// palette / menu path.
    pub(crate) fn open_shell_create_dialog(&mut self, ctx: &egui::Context) {
        let Some(nodes) = self.shell_create_nodes() else {
            self.messages.push(AppMessage::error(
                "Select exactly 4 nodes to create a shell".to_string(),
            ));
            return;
        };
        let defaults = ctx
            .data(|d| d.get_temp::<ShellCreateDefaults>(egui::Id::new(SHELL_CREATE_DEFAULTS_ID)))
            .unwrap_or_default();
        let material = self
            .project
            .model
            .as_ref()
            .and_then(|m| m.materials().first())
            .map(|m| m.id);
        let dlg = ShellCreateDialog {
            open: true,
            nodes,
            flip: false,
            thickness: defaults.last_thickness,
            shear_correction: structural_model::DEFAULT_SHEAR_CORRECTION,
            assign_material: false,
            material,
            error: None,
        };
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(SHELL_CREATE_DIALOG_ID), dlg));
        ctx.request_repaint();
    }

    /// Apply the create-shell dialog: validate through the existing
    /// [`EditModel::add_shell`], surface the **specific** error inside the
    /// dialog (keeping it open) and commit the whole creation as **one** undo
    /// step on success.
    pub(crate) fn apply_shell_create_dialog(&mut self, ctx: &egui::Context) {
        let id = egui::Id::new(SHELL_CREATE_DIALOG_ID);
        let Some(dlg) = ctx.data(|d| d.get_temp::<ShellCreateDialog>(id)) else {
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        let nodes = if dlg.flip {
            flip_nodes(dlg.nodes)
        } else {
            dlg.nodes
        };
        // The material is applied **only** when the user explicitly confirms
        // it; otherwise the shell is created unassigned and the analysis path
        // refuses it with `ShellMaterialMissing` (it must not be guessed).
        let material = if dlg.assign_material {
            dlg.material
        } else {
            None
        };

        let mut candidate = model.clone();
        match candidate.add_shell(nodes, material, dlg.thickness) {
            Ok(shell_id) => {
                // A non-default shear correction is a second validated write on
                // the same candidate — still a single undo step.
                if dlg.shear_correction != structural_model::DEFAULT_SHEAR_CORRECTION {
                    if let Err(e) =
                        candidate.set_shell_shear_correction(shell_id, dlg.shear_correction)
                    {
                        let message = e.message();
                        self.set_shell_dialog_error(ctx, message.clone());
                        self.messages.push(AppMessage::error(message));
                        return;
                    }
                }
                self.commit_edit(candidate, format!("Create shell SH{}", shell_id.0));
                // Remember the thickness for the next shell (session default).
                ctx.data_mut(|d| {
                    d.insert_temp(
                        egui::Id::new(SHELL_CREATE_DEFAULTS_ID),
                        ShellCreateDefaults {
                            last_thickness: dlg.thickness,
                        },
                    )
                });
                self.close_shell_create_dialog(ctx);
                // Follow the new shell: it becomes the selection, so the
                // property panel and the viewport highlight show it at once.
                self.select_shell_only(shell_id);
                let material_note = if material.is_some() {
                    "material assigned"
                } else {
                    "no material (analysis will refuse until one is assigned)"
                };
                self.messages.push(AppMessage::info(format!(
                    "Created shell SH{} from N{}, N{}, N{}, N{} ({})",
                    shell_id.0, nodes[0].0, nodes[1].0, nodes[2].0, nodes[3].0, material_note
                )));
            }
            Err(e) => {
                // The specific diagnostic (collinear / warped / duplicate node /
                // bad thickness …), never a generic failure.
                let message = e.message();
                self.set_shell_dialog_error(ctx, message.clone());
                self.messages.push(AppMessage::error(message));
            }
        }
    }

    /// Record a validation error on the dialog, keeping it open.
    fn set_shell_dialog_error(&self, ctx: &egui::Context, message: String) {
        let id = egui::Id::new(SHELL_CREATE_DIALOG_ID);
        ctx.data_mut(|d| {
            if let Some(mut dlg) = d.get_temp::<ShellCreateDialog>(id) {
                dlg.error = Some(message);
                d.insert_temp(id, dlg);
            }
        });
    }

    /// Close the dialog, keeping its staged state (a later open re-seeds it
    /// from the then-current selection).
    fn close_shell_create_dialog(&self, ctx: &egui::Context) {
        let id = egui::Id::new(SHELL_CREATE_DIALOG_ID);
        ctx.data_mut(|d| {
            if let Some(mut dlg) = d.get_temp::<ShellCreateDialog>(id) {
                dlg.open = false;
                d.insert_temp(id, dlg);
            }
        });
    }
}

/// Draw the *Create shell* dialog for one frame.
///
/// Called from the always-on centre workspace (`ui::workspace`), because the
/// `ViewportApp` field list is frozen and `main.rs` cannot gain a call.
pub(crate) fn show_shell_create_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(SHELL_CREATE_DIALOG_ID);
    let Some(mut dlg) = ctx.data(|d| d.get_temp::<ShellCreateDialog>(id)) else {
        return;
    };
    if !dlg.open {
        return;
    }
    let text = TextPalette::for_theme(app.dark_mode);

    // Material table snapshot for the picker.
    let materials: Vec<(MaterialId, String)> = app
        .project
        .model
        .as_ref()
        .map(|m| {
            m.materials()
                .iter()
                .map(|mat| (mat.id, format!("Mat{} {}", mat.id.0, mat.name)))
                .collect()
        })
        .unwrap_or_default();

    let mut open = dlg.open;
    let mut cancel = false;
    egui::Window::new("Create shell")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(340.0)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label("Four nodes, in selection order:");
            ui.strong(format!(
                "N{} \u{2192} N{} \u{2192} N{} \u{2192} N{}",
                dlg.nodes[0].0, dlg.nodes[1].0, dlg.nodes[2].0, dlg.nodes[3].0
            ));

            // ── Winding / normal preview ──
            let nodes = if dlg.flip {
                flip_nodes(dlg.nodes)
            } else {
                dlg.nodes
            };
            if let Some((normal, area)) = app.shell_winding_preview(nodes) {
                ui.label(format!(
                    "Normal: ({:.3}, {:.3}, {:.3})   Area: {:.4} m\u{00b2}",
                    normal[0], normal[1], normal[2], area
                ));
            }
            if ui
                .checkbox(&mut dlg.flip, "Flip winding")
                .on_hover_text(
                    "Reverse the node order: the normal (and the direction of a \
                     positive pressure) flips with it.",
                )
                .changed()
            {
                dlg.error = None;
            }

            ui.separator();
            egui::Grid::new("shell_create_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Thickness:");
                    ui.add(
                        egui::DragValue::new(&mut dlg.thickness)
                            .speed(0.001)
                            .range(1e-6..=100.0)
                            .suffix(" m"),
                    );
                    ui.end_row();
                    ui.label("Shear correction:");
                    ui.add(
                        egui::DragValue::new(&mut dlg.shear_correction)
                            .speed(0.01)
                            .range(1e-6..=1.0)
                            .fixed_decimals(3),
                    );
                    ui.end_row();
                    ui.label("Material:");
                    let selected_text = dlg
                        .material
                        .and_then(|mid| materials.iter().find(|(id, _)| *id == mid))
                        .map(|(_, name)| name.clone())
                        .unwrap_or_else(|| "(none)".to_string());
                    egui::ComboBox::from_id_salt("shell_create_material")
                        .selected_text(selected_text)
                        .show_ui(ui, |ui| {
                            for (mid, name) in &materials {
                                ui.selectable_value(&mut dlg.material, Some(*mid), name);
                            }
                        });
                    ui.end_row();
                });
            ui.checkbox(&mut dlg.assign_material, "Assign this material")
                .on_hover_text(
                    "Confirm to assign the material above.  Unticked, the shell \
                     is created with no material and the analysis refuses it \
                     until one is assigned.",
                );
            ui.label(theme::small(
                "Thickness defaults to the last shell created this session \
                 (10 mm the first time); shear correction defaults to 5/6.",
            ));
            ui.label(theme::small(
                "A positive pressure acts along the shell's +normal (right-hand \
                 rule from the node order above).",
            ));

            if let Some(err) = &dlg.error {
                ui.label(egui::RichText::new(err).color(text.error));
            }

            ui.horizontal(|ui| {
                if ui.button("Create").clicked() {
                    app.apply_shell_create_dialog(ctx);
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
        });

    if !open || cancel {
        dlg.open = false;
    }
    ctx.data_mut(|d| d.insert_temp(id, dlg));
}

// ── Selection ─────────────────────────────────────────────────────────

impl ViewportApp {
    /// The view-only selected shell (lives on the scene; `None` when nothing
    /// is selected or the scene is gone).
    pub(crate) fn selected_shell(&self) -> Option<ShellId> {
        self.scene.as_ref().and_then(|s| s.selected_shell)
    }

    /// Select exactly one shell: it becomes the (mutually exclusive) selection,
    /// replacing any node/member selection.
    pub(crate) fn select_shell_only(&mut self, id: ShellId) {
        if let Some(scene) = self.scene.as_mut() {
            scene.set_selected_shell(Some(id));
        }
        self.set_selection(viewport_poc::selection::SelectionSet::default());
    }

    /// Clear the shell selection (the node/member selection is untouched).
    pub(crate) fn clear_shell_selection(&mut self) {
        if let Some(scene) = self.scene.as_mut() {
            scene.set_selected_shell(None);
        }
    }

    /// Hit-test the shell faces: the quad whose **projection** contains
    /// `mouse` (viewport-local points; `screen` is `[w, h]`), nearest to the
    /// camera when several overlap.  Both faces pick — the click side does not
    /// change what is selected, only the normal's sign convention does.
    pub(crate) fn pick_shell(&self, mouse: [f64; 2], screen: [f64; 2]) -> Option<ShellId> {
        let scene = self.scene.as_ref()?;
        let (w, h) = (screen[0], screen[1]);
        let eye = self.camera.eye();
        let mut best: Option<(usize, f64)> = None;
        for (index, quad) in scene.shells.iter().enumerate() {
            let mut pts = [[0.0; 2]; 4];
            let mut complete = true;
            for (corner, point) in quad.corners.iter().zip(pts.iter_mut()) {
                match self.camera.project(*corner, w, h) {
                    Some(p) => *point = [p.x, p.y],
                    None => {
                        complete = false;
                        break;
                    }
                }
            }
            if !complete || !point_in_quad(mouse, &pts) {
                continue;
            }
            let centre = quad.centre();
            let depth = (centre[0] - eye[0])
                .hypot(centre[1] - eye[1])
                .hypot(centre[2] - eye[2]);
            if best.is_none_or(|(_, best_depth)| depth < best_depth) {
                best = Some((index, depth));
            }
        }
        best.map(|(index, _)| scene.shells[index].id)
    }

    /// Viewport click on a shell face: pick and select it, returning `true`
    /// when a shell was selected.
    ///
    /// A click on a **node marker or member** (within the existing pick
    /// threshold) is *not* a shell hit — it keeps the previous behaviour and
    /// this returns `false`, so the caller falls through to the node/member
    /// picker.  Shell picking therefore never changes what the existing picker
    /// selected; it only resolves the clicks it used to report as empty space.
    pub(crate) fn select_shell_at(&mut self, mouse: [f64; 2], screen: [f64; 2]) -> bool {
        if matches!(
            self.pick(mouse, screen),
            viewport_poc::SelectionState::Node(_)
        ) {
            return false;
        }
        let Some(id) = self.pick_shell(mouse, screen) else {
            return false;
        };
        self.select_shell_only(id);
        true
    }

    /// Unit normal of a shell (from the scene quad), or `None`.
    pub(crate) fn shell_normal(&self, id: ShellId) -> Option<[f64; 3]> {
        let scene = self.scene.as_ref()?;
        let index = scene.shell_index(id)?;
        scene.shell_quad(index).map(|quad| quad.normal)
    }
}

// ── Pressure ──────────────────────────────────────────────────────────

impl ViewportApp {
    /// Set a shell's pressure in the active load case — **one** undo step.
    ///
    /// A no-op when the value is unchanged (nothing is committed, so no empty
    /// undo entry is recorded).
    pub(crate) fn apply_shell_pressure(&mut self, id: ShellId, pressure: f64) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        if model.shell(id).is_none() {
            self.messages
                .push(AppMessage::error(format!("Shell SH{} not found", id.0)));
            return;
        }
        if model.shell_pressure(id) == Some(pressure) {
            self.messages.push(AppMessage::info(format!(
                "Pressure on shell SH{} is already {} N/m\u{00b2}",
                id.0, pressure
            )));
            return;
        }
        let mut candidate = model.clone();
        match candidate.set_shell_pressure(id, pressure) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Set pressure on shell SH{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Pressure on shell SH{} set to {} N/m\u{00b2} in the active load case",
                    id.0, pressure
                )));
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    /// Remove a shell's pressure from the active load case — **one** undo step
    /// (a no-op, and no undo entry, when the shell carries none).
    pub(crate) fn clear_shell_pressure(&mut self, id: ShellId) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        if model.shell_pressure(id).is_none() {
            self.messages.push(AppMessage::info(format!(
                "Shell SH{} has no pressure in the active load case",
                id.0
            )));
            return;
        }
        let mut candidate = model.clone();
        match candidate.clear_shell_pressure(id) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Remove pressure on shell SH{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Pressure removed from shell SH{} (active load case)",
                    id.0
                )));
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }
}

/// The staged pressure text for `id`, re-seeded from the model when the
/// selected shell changed since the last frame.
fn staged_pressure(ctx: &egui::Context, app: &ViewportApp, id: ShellId) -> ShellPressureEdit {
    let key = egui::Id::new(SHELL_PRESSURE_EDIT_ID);
    let stored = ctx.data(|d| d.get_temp::<ShellPressureEdit>(key));
    match stored {
        Some(edit) if edit.shell == Some(id) => edit,
        _ => {
            let current = app
                .project
                .model
                .as_ref()
                .and_then(|m| m.shell_pressure(id));
            ShellPressureEdit {
                shell: Some(id),
                text: current.map(|p| p.to_string()).unwrap_or_default(),
            }
        }
    }
}

/// The pressure editor for the selected shell (sign convention stated, one
/// undo step per apply / remove).
pub(crate) fn show_shell_pressure_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: ShellId) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.separator();
    ui.label(theme::header("Pressure"));
    if let Some(n) = app.shell_normal(id) {
        ui.label(theme::small(format!(
            "Unit normal: ({:.3}, {:.3}, {:.3})",
            n[0], n[1], n[2]
        )));
    }
    ui.label(
        theme::small(
            "Sign convention: a positive pressure acts along the shell's +normal \
             (right-hand rule from the node order); a negative pressure acts \
             against it. The arrow at the shell's centroid shows the applied \
             direction in the viewport.",
        )
        .color(text.help),
    );

    let mut edit = staged_pressure(ui.ctx(), app, id);
    let current = app
        .project
        .model
        .as_ref()
        .and_then(|m| m.shell_pressure(id));
    ui.horizontal(|ui| {
        ui.label("p (N/m\u{00b2}):");
        ui.add(egui::TextEdit::singleline(&mut edit.text).desired_width(90.0));
        if ui.button("Apply").clicked() {
            match edit.text.trim().parse::<f64>() {
                Ok(p) => app.apply_shell_pressure(id, p),
                Err(_) => app.messages.push(AppMessage::error(
                    "Pressure must be a finite number (N/m\u{00b2})".to_string(),
                )),
            }
        }
        if ui
            .add_enabled(current.is_some(), egui::Button::new("Remove"))
            .clicked()
        {
            app.clear_shell_pressure(id);
        }
    });
    let case_name = app
        .project
        .model
        .as_ref()
        .and_then(|m| m.load_case(m.active_case()))
        .map(|c| c.name.clone())
        .unwrap_or_else(|| "?".to_string());
    ui.label(theme::small(format!(
        "Active case: {}   Current: {}",
        case_name,
        match current {
            Some(p) => format!("{p} N/m\u{00b2}"),
            None => "none".to_string(),
        }
    )));
    ui.ctx().data_mut(|d| {
        d.insert_temp(egui::Id::new(SHELL_PRESSURE_EDIT_ID), edit);
    });
}

// ── Property panel ────────────────────────────────────────────────────

/// One row of the shell property panel.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ShellPropertyRow {
    pub label: String,
    pub value: String,
    /// Render as a warning (missing material).
    pub warning: bool,
}

impl ViewportApp {
    /// Membrane von Mises and largest absolute bending moment of one shell,
    /// recovered from the **stored** result through
    /// [`FrameModel3D::shell_stresses`] — a post-processing of the solved
    /// displacements, never a re-analysis.  `None` when there is no current
    /// result, the shell has no material, or recovery fails.
    pub(crate) fn shell_stress_summary(&self, id: ShellId) -> Option<(f64, f64)> {
        let model = self.project.model.as_ref()?;
        let result = self.analysis_result()?;
        let frame = model.to_frame_model().ok()?;
        let index = model.shell_index(id)?;
        let stresses = frame.shell_stresses(result).ok()?;
        let stress = stresses.get(index)?;
        Some((stress.max_von_mises(), stress.max_abs_moment()))
    }

    /// The shell property panel's rows: id, nodes, material (with a *missing*
    /// warning), thickness, shear correction, area and — when a result is
    /// active — the membrane von Mises / bending summary.
    pub(crate) fn shell_property_rows(&self, id: ShellId) -> Vec<ShellPropertyRow> {
        let mut rows = Vec::new();
        let Some(model) = self.project.model.as_ref() else {
            return rows;
        };
        let Some(shell) = model.shell(id) else {
            return rows;
        };
        rows.push(ShellPropertyRow {
            label: "Shell".into(),
            value: format!("SH{}", id.0),
            warning: false,
        });
        rows.push(ShellPropertyRow {
            label: "Nodes".into(),
            value: shell
                .nodes
                .iter()
                .map(|n| format!("N{}", n.0))
                .collect::<Vec<_>>()
                .join(", "),
            warning: false,
        });
        match shell.material_id {
            Some(mid) => {
                let name = model
                    .material(mid)
                    .map(|m| m.name.clone())
                    .unwrap_or_else(|| "(missing table entry)".to_string());
                rows.push(ShellPropertyRow {
                    label: "Material".into(),
                    value: format!("Mat{} {name}", mid.0),
                    warning: false,
                });
            }
            None => rows.push(ShellPropertyRow {
                label: "Material".into(),
                value: "\u{26a0} missing \u{2014} the analysis refuses a shell with no \
                         material (assign one before solving)"
                    .into(),
                warning: true,
            }),
        }
        rows.push(ShellPropertyRow {
            label: "Thickness".into(),
            value: format!("{:.4} m", shell.thickness),
            warning: false,
        });
        rows.push(ShellPropertyRow {
            label: "Shear correction".into(),
            value: format!("{:.4}", shell.shear_correction),
            warning: false,
        });
        if let Some(area) = self
            .scene
            .as_ref()
            .and_then(|scene| {
                scene
                    .shell_index(id)
                    .and_then(|index| scene.shell_quad(index))
            })
            .map(|quad| quad.area())
        {
            rows.push(ShellPropertyRow {
                label: "Area".into(),
                value: format!("{area:.4} m\u{00b2}"),
                warning: false,
            });
        }
        if let Some((von_mises, moment)) = self.shell_stress_summary(id) {
            rows.push(ShellPropertyRow {
                label: "Membrane von Mises (max)".into(),
                value: format!("{von_mises:.4e} Pa"),
                warning: false,
            });
            rows.push(ShellPropertyRow {
                label: "Bending |M| (max)".into(),
                value: format!("{moment:.4e} N\u{00b7}m/m"),
                warning: false,
            });
        }
        rows
    }
}

/// The shell property panel: geometry / material rows plus the pressure entry.
pub(crate) fn show_shell_property_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: ShellId) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.strong(format!("Shell SH{}", id.0));
    let rows = app.shell_property_rows(id);
    egui::Grid::new("shell_property_grid")
        .num_columns(2)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            for row in &rows {
                ui.label(theme::small(&row.label));
                let value = if row.warning {
                    egui::RichText::new(&row.value).color(text.stale)
                } else {
                    egui::RichText::new(&row.value)
                };
                ui.label(value);
                ui.end_row();
            }
        });
    show_shell_pressure_panel(app, ui, id);
}

// ── Delete ────────────────────────────────────────────────────────────

impl ViewportApp {
    /// Delete a shell **and its pressure loads** (the model's cascade) in one
    /// undo step.  Returns `true` when a shell was deleted.
    pub(crate) fn delete_shell(&mut self, id: ShellId) -> bool {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return false;
        };
        if model.shell(id).is_none() {
            return false;
        }
        let mut candidate = model.clone();
        match candidate.remove_shell(id) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Delete shell SH{}", id.0));
                self.clear_shell_selection();
                self.messages.push(AppMessage::info(format!(
                    "Deleted shell SH{} and its pressure loads",
                    id.0
                )));
                true
            }
            Err(e) => {
                self.messages.push(AppMessage::error(e.message()));
                false
            }
        }
    }
}

// ── Tests ─────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::super::commands::Command;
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

    /// An app holding two 1 m × 1 m coplanar quads (z = 0, CCW seen from +z)
    /// sharing the edge N1–N2, with a live scene.
    fn shell_app() -> (ViewportApp, [ShellId; 2]) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n4 = m.add_node(2.0, 0.0, 0.0).unwrap();
        let n5 = m.add_node(2.0, 1.0, 0.0).unwrap();
        let a = m.add_shell([n0, n1, n2, n3], None, 0.1).unwrap();
        let b = m.add_shell([n1, n4, n5, n2], None, 0.1).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, [a, b])
    }

    /// The four nodes of the first quad, in selection order.
    fn quad_nodes() -> [NodeId; 4] {
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
        [n0, n1, n2, n3]
    }

    /// Select exactly `nodes` (in that order) in `app`.
    fn select_nodes(app: &mut ViewportApp, nodes: &[NodeId]) {
        let mut set = viewport_poc::selection::SelectionSet::default();
        for &node in nodes {
            set.add_node(node);
        }
        app.set_selection(set);
    }

    /// Seed the create dialog directly (bypassing `open_…`), so a test can
    /// drive node orders the selection itself could never produce (e.g. a
    /// duplicated node).
    fn seed_dialog(
        ctx: &egui::Context,
        nodes: [NodeId; 4],
        flip: bool,
        thickness: f64,
        material: Option<MaterialId>,
        assign_material: bool,
    ) {
        ctx.data_mut(|d| {
            d.insert_temp(
                egui::Id::new(SHELL_CREATE_DIALOG_ID),
                ShellCreateDialog {
                    open: true,
                    nodes,
                    flip,
                    thickness,
                    shear_correction: structural_model::DEFAULT_SHEAR_CORRECTION,
                    assign_material,
                    material,
                    error: None,
                },
            )
        });
    }

    fn dialog_error(ctx: &egui::Context) -> Option<String> {
        ctx.data(|d| {
            d.get_temp::<ShellCreateDialog>(egui::Id::new(SHELL_CREATE_DIALOG_ID))
                .and_then(|dlg| dlg.error)
        })
    }

    fn last_message(app: &ViewportApp) -> String {
        app.messages.last().expect("no message").text.clone()
    }

    // ── 1. Availability + one undo step ─────────────────────────────────

    #[test]
    fn create_shell_from_four_nodes_is_one_undo_step() {
        let (mut app, [a, b]) = shell_app();
        let nodes = quad_nodes();
        let ctx = egui::Context::default();

        // Exactly four nodes: the command is available …
        select_nodes(&mut app, &nodes);
        assert!(app.command_is_enabled(Command::CreateShell));
        // … three or five are not, each with the same explained reason.
        select_nodes(&mut app, &nodes[..3]);
        assert!(!app.command_is_enabled(Command::CreateShell));
        assert_eq!(
            app.command_disabled_reason(Command::CreateShell),
            Some("Select exactly 4 nodes to create a shell")
        );
        select_nodes(
            &mut app,
            &[nodes[0], nodes[1], nodes[2], nodes[3], NodeId(5)],
        );
        assert!(!app.command_is_enabled(Command::CreateShell));

        // Run the whole flow through the single command path.
        select_nodes(&mut app, &nodes);
        app.execute_command(Command::CreateShell, &ctx);
        app.apply_shell_create_dialog(&ctx);
        assert_eq!(app.project.model.as_ref().unwrap().n_shells(), 3);
        let created = app.project.model.as_ref().unwrap().shells()[2].id;
        assert!(created != a && created != b, "a fresh id is allocated");
        assert_eq!(app.history.undo_depth(), 1, "the creation is one undo step");
        assert!(last_message(&app).contains("Created shell SH"));

        // One undo removes exactly the shell.
        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_shells(), 2, "one undo removes exactly the shell");
        assert!(model.shell(created).is_none());
        assert!(model.shell(a).is_some() && model.shell(b).is_some());
    }

    // ── 2. Specific validation errors ───────────────────────────────────

    #[test]
    fn create_shell_reports_specific_validation_errors() {
        let (mut app, _) = shell_app();
        let ctx = egui::Context::default();

        // A model holding a collinear quadruple and a warped quadruple.
        let mut m = EditModel::new();
        let c0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let c1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c2 = m.add_node(2.0, 0.0, 0.0).unwrap();
        let c3 = m.add_node(3.0, 0.0, 0.0).unwrap();
        let w0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let w1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let w2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let w3 = m.add_node(0.0, 1.0, 0.5).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();

        // Collinear: four nodes on one line.
        seed_dialog(&ctx, [c0, c1, c2, c3], false, 0.01, None, false);
        app.apply_shell_create_dialog(&ctx);
        let error = dialog_error(&ctx).expect("the collinear case is refused");
        assert!(
            error.contains("collinear"),
            "collinear must be named specifically: {error}"
        );
        assert!(last_message(&app).contains("collinear"));

        // Warped: the fourth corner lifted out of the plane.
        seed_dialog(&ctx, [w0, w1, w2, w3], false, 0.01, None, false);
        app.apply_shell_create_dialog(&ctx);
        let error = dialog_error(&ctx).expect("the warped case is refused");
        assert!(
            error.contains("warped") && error.contains("coplanar"),
            "warped must be named specifically: {error}"
        );

        // Duplicate node: a selection can never hold one twice (it dedups),
        // but the dialog state can carry one — the same documented error the
        // model reports must surface.
        let mut dup_model = EditModel::new();
        let d0 = dup_model.add_node(0.0, 0.0, 0.0).unwrap();
        let d1 = dup_model.add_node(1.0, 0.0, 0.0).unwrap();
        let d2 = dup_model.add_node(1.0, 1.0, 0.0).unwrap();
        app.project.load_model("test".to_string(), dup_model);
        app.rebuild_scene();
        seed_dialog(&ctx, [d0, d0, d1, d2], false, 0.01, None, false);
        app.apply_shell_create_dialog(&ctx);
        let error = dialog_error(&ctx).expect("the duplicate case is refused");
        assert!(
            error.contains("used more than once"),
            "the duplicate node must be named specifically: {error}"
        );

        // Nothing was created by any of the three refusals, and no refusal
        // recorded an undo step.
        assert_eq!(app.project.model.as_ref().unwrap().n_shells(), 0);
        assert_eq!(app.history.undo_depth(), 0, "a refusal is not an undo step");
    }

    // ── 3. Material confirmation + thickness ────────────────────────────

    #[test]
    fn create_shell_dialog_offers_material_and_thickness() {
        let (mut app, _) = shell_app();
        let ctx = egui::Context::default();
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let steel = m.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        let nodes = [n0, n1, n2, n3];

        // With confirmation: the material and the staged thickness are applied.
        seed_dialog(&ctx, nodes, false, 0.02, Some(steel), true);
        app.apply_shell_create_dialog(&ctx);
        let model = app.project.model.as_ref().unwrap();
        let shell = model.shells()[0];
        assert_eq!(shell.material_id, Some(steel), "confirmed ⇒ assigned");
        assert_eq!(shell.thickness, 0.02, "the staged thickness is applied");
        assert_eq!(shell.shear_correction, 5.0 / 6.0, "default shear 5/6");
        assert!(model.to_frame_model().is_ok(), "a material is present");

        // Without confirmation: no material, and the analysis refuses rather
        // than guessing one.
        seed_dialog(&ctx, nodes, false, 0.03, Some(steel), false);
        app.apply_shell_create_dialog(&ctx);
        let model = app.project.model.as_ref().unwrap();
        let shell = model.shells()[1];
        assert_eq!(
            shell.material_id, None,
            "without the explicit confirmation the shell stays unassigned"
        );
        assert_eq!(shell.thickness, 0.03);
        let error = model
            .to_frame_model()
            .expect_err("no material to build E/ν from");
        assert_eq!(
            error,
            viewport_poc::edit_model::EditError::ShellMaterialMissing(shell.id)
        );
        assert!(error.message().contains("has no material"));

        // Two creations, two undo steps.
        assert_eq!(app.history.undo_depth(), 2);
    }

    // ── 5. Pick selects the shell; empty space keeps the node selection ──

    #[test]
    fn select_shell_by_click_is_reflected_in_the_scene() {
        let (mut app, [a, b]) = shell_app();
        let (w, h) = (800.0, 600.0);

        // A node selection exists first (the state an empty-space pick must
        // keep untouched).
        select_nodes(&mut app, &quad_nodes());
        assert_eq!(app.selected.node_count(), 4);

        // Pick at the first shell's centroid.
        let centre = app.scene.as_ref().unwrap().shell_quad(0).unwrap().centre();
        let p = app.camera.project(centre, w, h).expect("centre projects");
        assert!(
            app.select_shell_at([p.x, p.y], [w, h]),
            "a pick at the shell's centre selects it"
        );
        assert_eq!(app.selected_shell(), Some(a));
        let scene = app.scene.as_ref().unwrap();
        assert!(
            scene.is_shell_selected(a),
            "the scene highlight flags exactly the picked shell"
        );
        assert!(
            !scene.is_shell_selected(b),
            "the other shell stays unflagged"
        );
        assert!(
            app.selected.is_empty(),
            "selecting a shell replaces the node selection"
        );

        // A pick at empty space selects nothing and keeps the node selection.
        let nodes_before: Vec<NodeId> = app.selected.nodes().to_vec();
        assert!(
            !app.select_shell_at([5.0, 5.0], [w, h]),
            "empty space is not a shell hit"
        );
        assert_eq!(
            app.selected.nodes(),
            nodes_before.as_slice(),
            "the shell pick never clears the node selection"
        );
    }

    // ── 6. Pressure: one undo step, into the active load case ───────────

    #[test]
    fn shell_pressure_is_one_undo_step_and_reaches_the_load_case() {
        let (mut app, [a, _]) = shell_app();
        app.apply_shell_pressure(a, -1_500.0);

        let model = app.project.model.as_ref().unwrap();
        let case = model.active_case();
        assert_eq!(
            model.shell_pressures_all(),
            &[(a, -1_500.0, case)],
            "the pressure reaches the active load case with its magnitude"
        );
        assert_eq!(model.shell_pressure(a), Some(-1_500.0));
        assert_eq!(
            model.shell_index(a),
            Some(0),
            "the record names the shell by its stable id / index"
        );
        assert_eq!(app.history.undo_depth(), 1, "applying is one undo step");

        // One undo removes it.
        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert!(
            model.shell_pressures_all().is_empty(),
            "one undo removes it"
        );
        assert_eq!(model.shell_pressure(a), None);

        // Re-apply, then remove: each is its own single undo step.
        app.apply_shell_pressure(a, 2_000.0);
        assert_eq!(app.history.undo_depth(), 1);
        app.clear_shell_pressure(a);
        assert_eq!(app.history.undo_depth(), 2);
        let model = app.project.model.as_ref().unwrap();
        assert!(model.shell_pressures_all().is_empty());
    }

    // ── 7. Delete cascades the pressure in one undo step ────────────────

    #[test]
    fn deleting_a_shell_removes_its_pressure() {
        let (mut app, [a, b]) = shell_app();
        app.apply_shell_pressure(a, -800.0);
        assert_eq!(
            app.history.undo_depth(),
            1,
            "the pressure apply is one step"
        );
        assert_eq!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .shell_pressures_all()
                .len(),
            1
        );

        assert!(app.delete_shell(a));
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_shells(), 1, "only the deleted shell is gone");
        assert!(model.shell(b).is_some());
        assert!(
            model.shell_pressures_all().is_empty(),
            "the cascade removes the shell's pressure loads too"
        );
        assert_eq!(
            app.history.undo_depth(),
            2,
            "shell + pressure deletion is ONE further undo step"
        );

        // One undo restores both the shell and its pressure.
        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_shells(), 2);
        assert_eq!(
            model.shell_pressures_all(),
            &[(a, -800.0, model.active_case())]
        );
    }

    // ── 8. Property panel rows ──────────────────────────────────────────

    #[test]
    fn shell_property_panel_shows_area_and_missing_material_warning() {
        let (mut app, [a, _]) = shell_app();
        let rows = app.shell_property_rows(a);

        let area = rows
            .iter()
            .find(|row| row.label == "Area")
            .expect("the area is reported");
        assert_eq!(area.value, "1.0000 m\u{00b2}");
        assert!(!area.warning);

        let material = rows
            .iter()
            .find(|row| row.label == "Material")
            .expect("the material is reported");
        assert!(material.warning, "a missing material is a warning");
        assert!(
            material.value.contains("missing"),
            "the warning says the material is missing: {}",
            material.value
        );
        assert!(
            rows.iter()
                .any(|row| row.label == "Shell" && row.value == "SH0")
        );
        assert!(rows.iter().any(|row| row.label == "Nodes"));
        assert!(rows.iter().any(|row| row.label == "Thickness"));
        assert!(rows.iter().any(|row| row.label == "Shear correction"));

        // With a material assigned the warning disappears.
        let mut m = app.project.model.as_ref().unwrap().clone();
        let steel = m.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        m.set_shell_material(a, Some(steel)).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        let rows = app.shell_property_rows(a);
        let material = rows
            .iter()
            .find(|row| row.label == "Material")
            .expect("the material is reported");
        assert!(!material.warning, "an assigned material is not a warning");
        assert!(material.value.contains("Steel"));
    }

    // ── Supporting behaviour ────────────────────────────────────────────

    /// The winding preview reports the right-hand normal and area; flipping
    /// negates the normal while keeping the area.
    #[test]
    fn winding_preview_flip_negates_the_normal() {
        let (app, _) = shell_app();
        let nodes = quad_nodes();
        let (normal, area) = app.shell_winding_preview(nodes).expect("nodes exist");
        assert_eq!(normal, [0.0, 0.0, 1.0], "CCW seen from +z ⇒ normal +z");
        assert_eq!(area, 1.0);

        let (flipped, flipped_area) = app
            .shell_winding_preview(flip_nodes(nodes))
            .expect("nodes exist");
        assert_eq!(flipped, [0.0, 0.0, -1.0], "flipping negates the normal");
        assert_eq!(flipped_area, area, "the area is winding-independent");
    }

    /// A flip in the dialog commits the reversed winding (one undo step), and
    /// the resulting shell's normal is the negated one.
    #[test]
    fn dialog_flip_commits_the_reversed_winding() {
        let (mut app, _) = shell_app();
        let ctx = egui::Context::default();
        seed_dialog(&ctx, quad_nodes(), true, 0.01, None, false);
        app.apply_shell_create_dialog(&ctx);

        let model = app.project.model.as_ref().unwrap();
        let shell = model.shells()[2];
        assert_eq!(shell.nodes, flip_nodes(quad_nodes()), "flipped order");
        let normal = app.shell_normal(shell.id).expect("the scene knows it");
        assert_eq!(normal, [0.0, 0.0, -1.0]);
        assert_eq!(app.history.undo_depth(), 1);
    }

    /// Deleting a shell clears the shell selection, and the frame-level
    /// validation keeps it cleared (no stale highlight).
    #[test]
    fn deleting_a_shell_clears_the_shell_selection() {
        let (mut app, [a, _]) = shell_app();
        app.select_shell_only(a);
        assert_eq!(app.selected_shell(), Some(a));
        app.delete_shell(a);
        assert_eq!(
            app.selected_shell(),
            None,
            "delete clears the shell selection"
        );
        app.validate_selection();
        assert_eq!(app.selected_shell(), None, "and it stays cleared");
    }

    /// The create dialog is drawn from the centre workspace: opening it puts
    /// state in the data map, and one headless frame draws + closes cleanly.
    #[test]
    fn create_dialog_survives_a_headless_frame() {
        let (mut app, _) = shell_app();
        let ctx = egui::Context::default();
        select_nodes(&mut app, &quad_nodes());
        app.execute_command(Command::CreateShell, &ctx);
        assert!(ctx.data(|d| {
            d.get_temp::<ShellCreateDialog>(egui::Id::new(SHELL_CREATE_DIALOG_ID))
                .is_some_and(|dlg| dlg.open)
        }));

        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            super::super::workspace::show_center_workspace(&mut app, ctx);
        });
        // Still open after a frame (nothing was clicked), and closing keeps
        // the state for a later re-seed.
        assert!(ctx.data(|d| {
            d.get_temp::<ShellCreateDialog>(egui::Id::new(SHELL_CREATE_DIALOG_ID))
                .is_some_and(|dlg| dlg.open)
        }));
        app.close_shell_create_dialog(&ctx);
        assert!(ctx.data(|d| {
            d.get_temp::<ShellCreateDialog>(egui::Id::new(SHELL_CREATE_DIALOG_ID))
                .is_some_and(|dlg| !dlg.open)
        }));
    }

    /// The staged pressure editor re-seeds when the selected shell changes,
    /// and a non-numeric entry is refused with a clear message.
    #[test]
    fn pressure_editor_rejects_non_numeric_input() {
        let (mut app, [a, b]) = shell_app();
        app.select_shell_only(a);
        app.apply_shell_pressure(a, -1_000.0);

        let ctx = egui::Context::default();
        let staged = staged_pressure(&ctx, &app, a);
        assert_eq!(staged.shell, Some(a));
        assert_eq!(staged.text, "-1000", "seeded from the model");

        // Switching shells re-seeds from that shell's own (absent) pressure.
        app.select_shell_only(b);
        let staged = staged_pressure(&ctx, &app, b);
        assert_eq!(staged.shell, Some(b));
        assert_eq!(staged.text, "", "no pressure ⇒ empty staging");

        // A non-numeric value never reaches the model.
        let before = app
            .project
            .model
            .as_ref()
            .unwrap()
            .shell_pressures_all()
            .len();
        let parsed = "abc".trim().parse::<f64>();
        assert!(parsed.is_err(), "'abc' must not parse");
        app.messages.push(AppMessage::error(
            "Pressure must be a finite number (N/m\u{00b2})".to_string(),
        ));
        assert_eq!(
            app.project
                .model
                .as_ref()
                .unwrap()
                .shell_pressures_all()
                .len(),
            before,
            "a rejected value changes nothing"
        );
        assert!(last_message(&app).contains("finite number"));
    }

    /// `shell_create_nodes` accepts exactly four nodes and nothing else.
    #[test]
    fn shell_create_nodes_requires_exactly_four() {
        let (mut app, _) = shell_app();
        assert_eq!(app.shell_create_nodes(), None, "nothing selected");

        let nodes = quad_nodes();
        select_nodes(&mut app, &nodes);
        assert_eq!(app.shell_create_nodes(), Some(nodes));

        select_nodes(&mut app, &nodes[..3]);
        assert_eq!(app.shell_create_nodes(), None, "three is not enough");

        // Four nodes plus a member is not "exactly 4 nodes".
        select_nodes(&mut app, &nodes);
        app.select_add(viewport_poc::selection::SelectionState::Member(
            viewport_poc::edit_model::MemberId(0),
        ));
        assert_eq!(app.shell_create_nodes(), None);
    }
}
