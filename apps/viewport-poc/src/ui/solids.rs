//! Solid (continuum) user interaction: create / select / body load / property
//! panel.
//!
//! Solids are `Tet4` or `Hex8` elements.  They share one id space
//! ([`SolidId`]) and select through the scene's view-only
//! [`ViewportScene::selected_solid`], mutually exclusive with the node/member
//! and shell selections.
//!
//! All dialog state lives in egui's **data map** (the `ViewportApp` field list
//! is frozen), following the `ui/shells.rs` pattern.

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditSolidKind, NodeId, SolidId};

use structural_model::MaterialId;

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Data-map key of the create-solid dialog's whole state.
const SOLID_CREATE_DIALOG_ID: &str = "solid_create_dialog";

/// Data-map key of the create-solid session defaults (last kind).
const SOLID_CREATE_DEFAULTS_ID: &str = "solid_create_defaults";

/// Data-map key of the staged body-load editor.
const SOLID_LOAD_EDIT_ID: &str = "solid_load_edit";

// ── Data-map state ────────────────────────────────────────────────────

/// Session state of the *Create solid* dialog.
#[derive(Debug, Clone)]
struct SolidCreateDialog {
    open: bool,
    kind: EditSolidKind,
    /// Selected nodes, in selection order.
    nodes: Vec<NodeId>,
    /// Whether the user explicitly confirmed assigning the staged material.
    assign_material: bool,
    /// Material table entry offered by the dialog (the model's first entry).
    material: Option<MaterialId>,
    /// Specific validation error to surface inside the dialog, if any.
    error: Option<String>,
}

/// Session defaults shared between dialogs (egui data map, in-memory only).
#[derive(Debug, Clone, Copy)]
struct SolidCreateDefaults {
    last_kind: EditSolidKind,
}

impl Default for SolidCreateDefaults {
    fn default() -> Self {
        Self {
            last_kind: EditSolidKind::Tet4,
        }
    }
}

/// Staged body-load editor: the solid the values belong to plus the staged
/// direction and total force.  Re-seeded whenever the selected solid changes.
#[derive(Debug, Clone)]
struct SolidLoadEdit {
    solid: Option<SolidId>,
    direction: [f64; 3],
    magnitude: f64,
}

// ── Pure helpers ──────────────────────────────────────────────────────

/// Number of nodes an element kind needs.
fn required_nodes(kind: EditSolidKind) -> usize {
    match kind {
        EditSolidKind::Tet4 => 4,
        EditSolidKind::Hex8 => 8,
    }
}

/// Point-in-triangle test for the **projected** face (inclusive edges).
fn point_in_triangle(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let sign = |p1: [f64; 2], p2: [f64; 2], p3: [f64; 2]| {
        (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
    };
    let d1 = sign(p, a, b);
    let d2 = sign(p, b, c);
    let d3 = sign(p, c, a);
    let has_neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let has_pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(has_neg && has_pos)
}

/// Normalised direction, or `None` for a zero / non-finite vector.
fn unit_direction(direction: [f64; 3]) -> Option<[f64; 3]> {
    if !direction.iter().all(|v| v.is_finite()) {
        return None;
    }
    let len = direction[0].hypot(direction[1]).hypot(direction[2]);
    if len <= 1e-12 {
        return None;
    }
    Some([direction[0] / len, direction[1] / len, direction[2] / len])
}

// ── Create dialog ─────────────────────────────────────────────────────

impl ViewportApp {
    /// The selected nodes when they can form `kind` (exactly 4 or 8 nodes and
    /// no members), or `None`.
    pub(crate) fn solid_create_nodes(&self, kind: EditSolidKind) -> Option<Vec<NodeId>> {
        let required = required_nodes(kind);
        if self.selected.node_count() != required || self.selected.member_count() != 0 {
            return None;
        }
        Some(self.selected.nodes().to_vec())
    }

    /// Open the create-solid dialog, seeded from the current selection.
    ///
    /// The kind defaults to the last one used this session, falling back to the
    /// kind that matches the current selection.
    pub(crate) fn open_solid_create_dialog(&mut self, ctx: &egui::Context) {
        let defaults = ctx
            .data(|d| d.get_temp::<SolidCreateDefaults>(egui::Id::new(SOLID_CREATE_DEFAULTS_ID)))
            .unwrap_or_default();
        let selected_count = self.selected.node_count();
        let kind = if selected_count == 8 {
            EditSolidKind::Hex8
        } else if selected_count == 4 {
            EditSolidKind::Tet4
        } else {
            defaults.last_kind
        };
        let Some(nodes) = self.solid_create_nodes(kind) else {
            self.messages.push(AppMessage::error(format!(
                "Select exactly {} nodes to create a {}",
                required_nodes(kind),
                kind_label(kind)
            )));
            return;
        };
        let material = self
            .project
            .model
            .as_ref()
            .and_then(|m| m.materials().first())
            .map(|m| m.id);
        let dlg = SolidCreateDialog {
            open: true,
            kind,
            nodes,
            assign_material: false,
            material,
            error: None,
        };
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(SOLID_CREATE_DIALOG_ID), dlg));
        ctx.request_repaint();
    }

    /// Apply the dialog: validate through [`EditModel::add_solid_tet4`] /
    /// [`EditModel::add_solid_hex8`], surface the specific error inside the
    /// dialog, and commit one undo step on success.
    pub(crate) fn apply_solid_create_dialog(&mut self, ctx: &egui::Context) {
        let id = egui::Id::new(SOLID_CREATE_DIALOG_ID);
        let Some(dlg) = ctx.data(|d| d.get_temp::<SolidCreateDialog>(id)) else {
            return;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        if dlg.nodes.len() != required_nodes(dlg.kind) {
            let message = format!(
                "A {} needs exactly {} nodes",
                kind_label(dlg.kind),
                required_nodes(dlg.kind)
            );
            self.set_solid_dialog_error(ctx, message.clone());
            self.messages.push(AppMessage::error(message));
            return;
        }
        let material = if dlg.assign_material {
            dlg.material
        } else {
            None
        };
        let mut candidate = model.clone();
        let result: Result<SolidId, viewport_poc::edit_model::EditError> = match dlg.kind {
            EditSolidKind::Tet4 => {
                let nodes: [NodeId; 4] = dlg.nodes.as_slice().try_into().expect("length checked");
                candidate.add_solid_tet4(nodes, material)
            }
            EditSolidKind::Hex8 => {
                let nodes: [NodeId; 8] = dlg.nodes.as_slice().try_into().expect("length checked");
                candidate.add_solid_hex8(nodes, material)
            }
        };
        match result {
            Ok(solid_id) => {
                self.commit_edit(
                    candidate,
                    format!("Create {} solid So{}", kind_label(dlg.kind), solid_id.0),
                );
                ctx.data_mut(|d| {
                    d.insert_temp(
                        egui::Id::new(SOLID_CREATE_DEFAULTS_ID),
                        SolidCreateDefaults {
                            last_kind: dlg.kind,
                        },
                    )
                });
                self.close_solid_create_dialog(ctx);
                self.select_solid_only(solid_id);
                let material_note = if material.is_some() {
                    "material assigned"
                } else {
                    "no material (analysis will refuse until one is assigned)"
                };
                self.messages.push(AppMessage::info(format!(
                    "Created {} solid So{} ({})",
                    kind_label(dlg.kind),
                    solid_id.0,
                    material_note
                )));
            }
            Err(e) => {
                let message = e.message();
                self.set_solid_dialog_error(ctx, message.clone());
                self.messages.push(AppMessage::error(message));
            }
        }
    }

    fn set_solid_dialog_error(&self, ctx: &egui::Context, message: String) {
        let id = egui::Id::new(SOLID_CREATE_DIALOG_ID);
        ctx.data_mut(|d| {
            if let Some(mut dlg) = d.get_temp::<SolidCreateDialog>(id) {
                dlg.error = Some(message);
                d.insert_temp(id, dlg);
            }
        });
    }

    fn close_solid_create_dialog(&self, ctx: &egui::Context) {
        let id = egui::Id::new(SOLID_CREATE_DIALOG_ID);
        ctx.data_mut(|d| {
            if let Some(mut dlg) = d.get_temp::<SolidCreateDialog>(id) {
                dlg.open = false;
                d.insert_temp(id, dlg);
            }
        });
    }
}

/// Short user-facing name of a solid kind.
fn kind_label(kind: EditSolidKind) -> &'static str {
    match kind {
        EditSolidKind::Tet4 => "Tet4",
        EditSolidKind::Hex8 => "Hex8",
    }
}

/// Draw the *Create solid* dialog for one frame.
pub(crate) fn show_solid_create_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(SOLID_CREATE_DIALOG_ID);
    let Some(mut dlg) = ctx.data(|d| d.get_temp::<SolidCreateDialog>(id)) else {
        return;
    };
    if !dlg.open {
        return;
    }
    let text = TextPalette::for_theme(app.dark_mode);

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
    let mut submitted = false;
    egui::Window::new("Create solid")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(360.0)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("Kind:");
                for kind in [EditSolidKind::Tet4, EditSolidKind::Hex8] {
                    if ui
                        .radio_value(&mut dlg.kind, kind, kind_label(kind))
                        .changed()
                    {
                        // Retarget the staged nodes when the current selection
                        // already fits the new kind (e.g. 8 nodes -> Hex8).
                        if let Some(nodes) = app.solid_create_nodes(kind) {
                            dlg.nodes = nodes;
                        }
                        dlg.error = None;
                    }
                }
            });
            ui.label(format!(
                "Requires exactly {} selected nodes, in element order:",
                required_nodes(dlg.kind)
            ));
            ui.strong(
                dlg.nodes
                    .iter()
                    .map(|n| format!("N{}", n.0))
                    .collect::<Vec<_>>()
                    .join(" \u{2192} "),
            );
            if dlg.nodes.len() != required_nodes(dlg.kind) {
                ui.label(
                    egui::RichText::new(format!(
                        "The current selection has {} node(s); reselect exactly {}.",
                        dlg.nodes.len(),
                        required_nodes(dlg.kind)
                    ))
                    .color(text.stale),
                );
            }
            ui.label(theme::small(
                "Tet4 nodes: base 0-1-2 counter-clockwise seen from node 3. \
                     Hex8 nodes: bottom face 0-1-2-3 CCW seen from the top face 4-5-6-7.",
            ));
            ui.separator();
            ui.checkbox(&mut dlg.assign_material, "Assign material");
            if dlg.assign_material {
                let current = dlg
                    .material
                    .map(|m| format!("Mat{}", m.0))
                    .unwrap_or_else(|| "(none)".into());
                egui::ComboBox::from_id_salt("solid_create_material")
                    .selected_text(current)
                    .show_ui(ui, |ui| {
                        for (mid, name) in &materials {
                            ui.selectable_value(&mut dlg.material, Some(*mid), name);
                        }
                    });
            }
            if let Some(error) = &dlg.error {
                ui.label(egui::RichText::new(error).color(text.stale));
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Create").clicked() {
                    submitted = true;
                    app.apply_solid_create_dialog(ctx);
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
        });
    if submitted {
        // `apply_solid_create_dialog` wrote the authoritative state (closed on
        // success, with the specific error on failure); do not overwrite it
        // with this frame's stale copy.
        return;
    }
    if !open || cancel {
        dlg.open = false;
    }
    ctx.data_mut(|d| d.insert_temp(id, dlg));
}

// ── Selection ─────────────────────────────────────────────────────────

impl ViewportApp {
    /// The view-only selected solid, if any.
    pub(crate) fn selected_solid(&self) -> Option<SolidId> {
        self.scene.as_ref().and_then(|s| s.selected_solid)
    }

    /// Select exactly one solid, replacing any other selection.
    pub(crate) fn select_solid_only(&mut self, id: SolidId) {
        if let Some(scene) = self.scene.as_mut() {
            scene.set_selected_solid(Some(id));
            scene.set_selected_shell(None);
        }
        self.set_selection(viewport_poc::selection::SelectionSet::default());
    }

    /// Clear the solid selection (other selections are untouched).
    pub(crate) fn clear_solid_selection(&mut self) {
        if let Some(scene) = self.scene.as_mut() {
            scene.set_selected_solid(None);
        }
    }

    /// Hit-test the solid boundary faces: the cell whose projected face
    /// contains `mouse`, nearest to the camera when several overlap.
    pub(crate) fn pick_solid(&self, mouse: [f64; 2], screen: [f64; 2]) -> Option<SolidId> {
        let scene = self.scene.as_ref()?;
        let (w, h) = (screen[0], screen[1]);
        let eye = self.camera.eye();
        let mut best: Option<(usize, f64)> = None;
        for (index, cell) in scene.solids.iter().enumerate() {
            let mut hit = false;
            for triangle in cell.triangles() {
                let mut pts = [[0.0_f64; 2]; 3];
                let mut complete = true;
                for (corner, point) in triangle.iter().zip(pts.iter_mut()) {
                    match self.camera.project(*corner, w, h) {
                        Some(p) => *point = [p.x, p.y],
                        None => {
                            complete = false;
                            break;
                        }
                    }
                }
                if complete && point_in_triangle(mouse, pts[0], pts[1], pts[2]) {
                    hit = true;
                    break;
                }
            }
            if !hit {
                continue;
            }
            let centre = cell.centre();
            let depth = (centre[0] - eye[0])
                .hypot(centre[1] - eye[1])
                .hypot(centre[2] - eye[2]);
            if best.is_none_or(|(_, best_depth)| depth < best_depth) {
                best = Some((index, depth));
            }
        }
        best.map(|(index, _)| scene.solids[index].id)
    }

    /// Viewport click on a solid: pick and select it, returning `true` when a
    /// solid was selected.  A node/member hit keeps the existing behaviour.
    pub(crate) fn select_solid_at(&mut self, mouse: [f64; 2], screen: [f64; 2]) -> bool {
        if matches!(
            self.pick(mouse, screen),
            viewport_poc::SelectionState::Node(_)
        ) {
            return false;
        }
        let Some(id) = self.pick_solid(mouse, screen) else {
            return false;
        };
        self.select_solid_only(id);
        true
    }
}

// ── Body load ─────────────────────────────────────────────────────────

impl ViewportApp {
    /// Set a solid's body load in the active case: `direction` is a unit
    /// vector after normalisation, `magnitude` the **total force** in N.
    pub(crate) fn apply_solid_body_load(
        &mut self,
        id: SolidId,
        direction: [f64; 3],
        magnitude: f64,
    ) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        if model.solid_kind(id).is_none() {
            self.messages
                .push(AppMessage::error(format!("Solid So{} not found", id.0)));
            return;
        }
        let Some(unit) = unit_direction(direction) else {
            self.messages.push(AppMessage::error(
                "Body load direction must be a non-zero vector".to_string(),
            ));
            return;
        };
        if model.solid_load(id) == Some((unit, magnitude)) {
            self.messages.push(AppMessage::info(format!(
                "Body load on solid So{} is unchanged",
                id.0
            )));
            return;
        }
        let mut candidate = model.clone();
        match candidate.set_solid_load(id, unit, magnitude) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Set body load on solid So{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Body load on solid So{} set to {} N in the active load case",
                    id.0, magnitude
                )));
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    /// Remove a solid's body load from the active case (one undo step).
    pub(crate) fn clear_solid_body_load(&mut self, id: SolidId) {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        };
        if model.solid_load(id).is_none() {
            self.messages.push(AppMessage::info(format!(
                "Solid So{} has no body load in the active load case",
                id.0
            )));
            return;
        }
        let mut candidate = model.clone();
        match candidate.clear_solid_load(id) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Remove body load on solid So{}", id.0));
                self.messages.push(AppMessage::info(format!(
                    "Body load removed from solid So{} (active load case)",
                    id.0
                )));
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }
}

fn staged_solid_load(ctx: &egui::Context, app: &ViewportApp, id: SolidId) -> SolidLoadEdit {
    let key = egui::Id::new(SOLID_LOAD_EDIT_ID);
    let stored = ctx.data(|d| d.get_temp::<SolidLoadEdit>(key));
    match stored {
        Some(edit) if edit.solid == Some(id) => edit,
        _ => {
            let current = app.project.model.as_ref().and_then(|m| m.solid_load(id));
            let (direction, magnitude) = current.unwrap_or(([0.0, -1.0, 0.0], 0.0));
            SolidLoadEdit {
                solid: Some(id),
                direction,
                magnitude,
            }
        }
    }
}

/// The body-load editor for the selected solid.
pub(crate) fn show_solid_body_load_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: SolidId) {
    let text = TextPalette::for_theme(app.dark_mode);
    ui.separator();
    ui.label(theme::header("Body load"));
    ui.label(theme::small(
        "Total force (N) along the direction; the analysis converts it to force \
             per unit volume (N/m\u{00b3}) by the element volume.",
    ));
    let mut edit = staged_solid_load(ui.ctx(), app, id);
    egui::Grid::new("solid_load_grid")
        .num_columns(2)
        .spacing([10.0, 4.0])
        .show(ui, |ui| {
            ui.label("Direction:");
            ui.horizontal(|ui| {
                for (axis, label) in ["X", "Y", "Z"].iter().enumerate() {
                    ui.label(*label);
                    ui.add(
                        egui::DragValue::new(&mut edit.direction[axis])
                            .speed(0.05)
                            .range(-1.0..=1.0),
                    );
                }
            });
            ui.end_row();
            ui.label("Total force:");
            ui.add(
                egui::DragValue::new(&mut edit.magnitude)
                    .speed(1.0)
                    .suffix(" N"),
            );
            ui.end_row();
        });
    if let Some(unit) = unit_direction(edit.direction) {
        ui.label(theme::small(format!(
            "Unit direction: ({:.3}, {:.3}, {:.3})",
            unit[0], unit[1], unit[2]
        )));
    } else {
        ui.label(egui::RichText::new("Direction must be non-zero").color(text.stale));
    }
    ui.ctx().data_mut(|d| {
        d.insert_temp(egui::Id::new(SOLID_LOAD_EDIT_ID), edit.clone());
    });
    ui.horizontal(|ui| {
        if ui.button("Apply").clicked() {
            app.apply_solid_body_load(id, edit.direction, edit.magnitude);
        }
        if ui.button("Remove").clicked() {
            app.clear_solid_body_load(id);
        }
    });
}

// ── Property panel ────────────────────────────────────────────────────

impl ViewportApp {
    /// Property rows: id, kind, nodes, material (with a missing warning),
    /// volume and body load of the active case.
    pub(crate) fn solid_property_rows(&self, id: SolidId) -> Vec<(String, String, bool)> {
        let mut rows = Vec::new();
        let Some(model) = self.project.model.as_ref() else {
            return rows;
        };
        let Some(kind) = model.solid_kind(id) else {
            return rows;
        };
        rows.push(("Solid".into(), format!("So{}", id.0), false));
        rows.push(("Kind".into(), kind_label(kind).into(), false));
        let nodes = model
            .solid_nodes(id)
            .map(|nodes| {
                nodes
                    .iter()
                    .map(|n| format!("N{}", n.0))
                    .collect::<Vec<_>>()
                    .join(", ")
            })
            .unwrap_or_default();
        rows.push(("Nodes".into(), nodes, false));
        match model.solid_material(id).flatten() {
            Some(mid) => {
                let name = model
                    .material(mid)
                    .map(|m| m.name.clone())
                    .unwrap_or_else(|| "(missing table entry)".to_string());
                rows.push(("Material".into(), format!("Mat{} {name}", mid.0), false));
            }
            None => rows.push((
                "Material".into(),
                "\u{26a0} missing \u{2014} the analysis refuses a solid with no material \
                 (assign one before solving)"
                    .into(),
                true,
            )),
        }
        if let Some(volume) = model.solid_volume(id) {
            rows.push(("Volume".into(), format!("{volume:.4e} m\u{00b3}"), false));
        }
        if let Some((_, magnitude)) = model.solid_load(id) {
            rows.push(("Body load".into(), format!("{magnitude:.4e} N"), false));
        }
        rows
    }
}

/// The solid property panel: rows plus the body-load editor.
pub(crate) fn show_solid_property_panel(app: &mut ViewportApp, ui: &mut egui::Ui, id: SolidId) {
    let text = TextPalette::for_theme(app.dark_mode);
    let Some(kind) = app.project.model.as_ref().and_then(|m| m.solid_kind(id)) else {
        return;
    };
    ui.strong(format!("{} solid So{}", kind_label(kind), id.0));
    let rows = app.solid_property_rows(id);
    egui::Grid::new("solid_property_grid")
        .num_columns(2)
        .spacing([10.0, 3.0])
        .show(ui, |ui| {
            for (label, value, warning) in &rows {
                ui.label(theme::small(label));
                let text = if *warning {
                    egui::RichText::new(value).color(text.stale)
                } else {
                    egui::RichText::new(value)
                };
                ui.label(text);
                ui.end_row();
            }
        });
    show_solid_body_load_panel(app, ui, id);
}

// ── Delete ────────────────────────────────────────────────────────────

impl ViewportApp {
    /// Delete a solid **and its body loads** in one undo step.
    pub(crate) fn delete_solid(&mut self, id: SolidId) -> bool {
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return false;
        };
        if model.solid_kind(id).is_none() {
            return false;
        }
        let mut candidate = model.clone();
        match candidate.remove_solid(id) {
            Ok(()) => {
                self.commit_edit(candidate, format!("Delete solid So{}", id.0));
                self.clear_solid_selection();
                self.messages.push(AppMessage::info(format!(
                    "Deleted solid So{} and its body loads",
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
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;
    use viewport_poc::selection::SelectionSet;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    fn select_nodes(app: &mut ViewportApp, nodes: &[NodeId]) {
        let mut set = SelectionSet::default();
        for &node in nodes {
            set.add_node(node);
        }
        app.set_selection(set);
    }

    fn last_message(app: &ViewportApp) -> String {
        app.messages.last().expect("no message").text.clone()
    }

    /// Four nodes of a unit tetrahedron with positive volume.
    fn tet_app() -> (ViewportApp, [NodeId; 4]) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
        let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, [n0, n1, n2, n3])
    }

    /// Eight nodes of a unit cube (bottom 0-3, top 4-7, same order).
    fn hex_app() -> (ViewportApp, [NodeId; 8]) {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let mut nodes = [NodeId(0); 8];
        let corners = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (1.0, 1.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 1.0),
            (1.0, 1.0, 1.0),
            (0.0, 1.0, 1.0),
        ];
        for (slot, (x, y, z)) in corners.into_iter().enumerate() {
            nodes[slot] = m.add_node(x, y, z).unwrap();
        }
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, nodes)
    }

    #[test]
    fn create_tet4_from_four_nodes_is_one_undo_step() {
        let (mut app, nodes) = tet_app();
        let ctx = egui::Context::default();

        select_nodes(&mut app, &nodes);
        assert!(app.command_is_enabled(Command::CreateSolid));
        select_nodes(&mut app, &nodes[..3]);
        assert!(!app.command_is_enabled(Command::CreateSolid));

        select_nodes(&mut app, &nodes);
        app.execute_command(Command::CreateSolid, &ctx);
        app.apply_solid_create_dialog(&ctx);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_solids(), 1);
        let id = model.solid_tet4s()[0].id;
        assert_eq!(app.history.undo_depth(), 1, "the creation is one undo step");
        assert_eq!(app.selected_solid(), Some(id));
        assert!(last_message(&app).contains("Created Tet4 solid"));

        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().n_solids(), 0);
    }

    #[test]
    fn create_hex8_from_eight_nodes_and_measure_volume() {
        let (mut app, nodes) = hex_app();
        let ctx = egui::Context::default();

        select_nodes(&mut app, &nodes);
        app.execute_command(Command::CreateSolid, &ctx);
        app.apply_solid_create_dialog(&ctx);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_solids(), 1);
        let id = model.solid_hex8s()[0].id;
        let volume = model.solid_volume(id).expect("hex volume");
        assert!(
            (volume - 1.0).abs() < 1e-12,
            "unit cube volume, got {volume}"
        );
    }

    #[test]
    fn body_load_is_normalised_and_removed_in_one_step() {
        let (mut app, nodes) = tet_app();
        let ctx = egui::Context::default();
        select_nodes(&mut app, &nodes);
        app.execute_command(Command::CreateSolid, &ctx);
        app.apply_solid_create_dialog(&ctx);
        let id = app.project.model.as_ref().unwrap().solid_tet4s()[0].id;
        assert_eq!(app.history.undo_depth(), 1);

        app.apply_solid_body_load(id, [0.0, -2.0, 0.0], 100.0);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.solid_load(id), Some(([0.0, -1.0, 0.0], 100.0)));
        assert_eq!(app.history.undo_depth(), 2, "one undo step per apply");

        app.clear_solid_body_load(id);
        assert_eq!(app.project.model.as_ref().unwrap().solid_load(id), None);
        assert_eq!(app.history.undo_depth(), 3);
    }

    #[test]
    fn delete_solid_cascades_body_loads() {
        let (mut app, nodes) = tet_app();
        let ctx = egui::Context::default();
        select_nodes(&mut app, &nodes);
        app.execute_command(Command::CreateSolid, &ctx);
        app.apply_solid_create_dialog(&ctx);
        let id = app.project.model.as_ref().unwrap().solid_tet4s()[0].id;
        app.apply_solid_body_load(id, [1.0, 0.0, 0.0], 10.0);

        assert!(app.delete_solid(id));
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_solids(), 0);
        assert_eq!(model.solid_load(id), None);
        assert_eq!(app.selected_solid(), None);
    }

    #[test]
    fn scene_contains_solid_faces_and_bounding_box() {
        let (mut app, nodes) = tet_app();
        app.project
            .model
            .as_mut()
            .unwrap()
            .add_solid_tet4(nodes, None)
            .unwrap();
        app.rebuild_scene();
        let scene = app.scene.as_ref().unwrap();
        assert_eq!(scene.n_solids(), 1);
        assert_eq!(scene.solid_triangles().len(), 4, "Tet4 has four faces");
        let (min, max) = scene.bounding_box();
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert_eq!(max, [1.0, 1.0, 1.0]);
    }
}
