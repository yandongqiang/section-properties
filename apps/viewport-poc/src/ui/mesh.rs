//! Regular mesh generation: the *shell grid* and *hex block* dialogs.
//!
//! [`EditModel::add_shell_mesh`] and [`EditModel::add_hex_mesh`] already build
//! welded, atomic meshes (one revision bump ⇒ one undo step).  This module is
//! the **user interaction** layer on top of them, mirroring
//! [`ui/shells.rs`](super::shells) and [`ui/solids.rs`](super::solids):
//!
//! * **Create shell mesh** — [`Command::CreateShellMesh`] fills a
//!   parallelogram (`origin`, `u`, `v`, `nu × nv`) with `Quad4` shells.
//! * **Create hex mesh** — [`Command::CreateHexMesh`] fills a parallelepiped
//!   (`origin`, `u`, `v`, `w`, `nu × nv × nw`) with `Hex8` solids.
//!
//! Both dialogs are reached from the *Edit* menu and the command palette (one
//! `Command` path, see [`super::commands`]) and are drawn by the always-on
//! centre workspace ([`super::workspace`]).
//!
//! # The preview is a dry run, not a guess
//!
//! Every frame the dialog asks for a [`MeshPreviewData`]: the result of
//! running the *real* mesh command on a **clone** of the current model.  The
//! counts shown are therefore the counts the commit will produce, and an
//! invalid spec shows the model's own diagnostic instead of a generic failure.
//!
//! The dry run also yields the nodes it **welded** onto existing ones: the new
//! elements of the cloned model reference node ids that already existed
//! *before* the run (a created node gets a fresh id from `next_node_id`, so an
//! id present in both models is exactly a welded node).  Those ids and their
//! positions are what the viewport highlights — the seam is derived from the
//! commit path, never approximated from a duplicated tolerance rule.
//!
//! The dry run is **cached** in egui's data map keyed by a hash of the spec
//! plus the model revision, so editing the dialog does not clone the model
//! every frame.
//!
//! All dialog state lives in egui's **data map** (the `ViewportApp` field list
//! is frozen — see `ui/actions.rs`).

use std::collections::HashSet;
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use egui;

use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditModel, MeshAxes, MeshBox, MeshReport, NodeId};

use structural_model::MaterialId;

use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Default shell thickness (metres) for the first mesh of a session: a 100 mm
/// plate.  After the first successful shell mesh the dialog defaults to the
/// **last thickness used** (session memory, egui data map).
pub const MESH_DEFAULT_THICKNESS: f64 = 0.1;

/// The work plane the meshes are laid out on: the app's ground plane origin.
///
/// The application has a single, global work plane (the ground grid at the
/// world origin); there is no per-view work plane to read.  Both dialogs seed
/// `origin` from here.
pub const MESH_WORK_PLANE_ORIGIN: [f64; 3] = [0.0, 0.0, 0.0];

/// The note shown (and pushed with the commit message) when the staged
/// material is *none*: the same rule the shell / solid dialogs state.
pub const MESH_NO_MATERIAL_NOTE: &str =
    "No material \u{2014} analysis will refuse these elements until one is assigned.";

/// Data-map key of the shell-grid dialog's whole state.
const SHELL_MESH_DIALOG_ID: &str = "shell_mesh_dialog";

/// Data-map key of the hex-block dialog's whole state.
const HEX_MESH_DIALOG_ID: &str = "hex_mesh_dialog";

/// Data-map key of the shell-grid dry-run cache.
const SHELL_MESH_PREVIEW_ID: &str = "shell_mesh_preview";

/// Data-map key of the hex-block dry-run cache.
const HEX_MESH_PREVIEW_ID: &str = "hex_mesh_preview";

/// Data-map key of the cross-dialog session defaults (last thickness).
const MESH_DEFAULTS_ID: &str = "mesh_dialog_defaults";

// ── Specs ─────────────────────────────────────────────────────────────

/// The staged shell-grid specification: exactly the arguments of
/// [`EditModel::add_shell_mesh`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct ShellMeshSpec {
    origin: [f64; 3],
    /// Edge vector of the **whole** region along u.
    u: [f64; 3],
    /// Edge vector of the **whole** region along v.
    v: [f64; 3],
    nu: usize,
    nv: usize,
    material: Option<MaterialId>,
    thickness: f64,
    shear_correction: f64,
}

impl ShellMeshSpec {
    fn axes(&self) -> MeshAxes {
        MeshAxes {
            origin: self.origin,
            u: self.u,
            v: self.v,
        }
    }

    /// Hash of everything that changes the dry run (the model revision is
    /// folded in by the caller).
    fn key(&self, revision: u64) -> u64 {
        let values = [
            self.origin[0],
            self.origin[1],
            self.origin[2],
            self.u[0],
            self.u[1],
            self.u[2],
            self.v[0],
            self.v[1],
            self.v[2],
            self.thickness,
            self.shear_correction,
        ];
        mesh_key(
            "shell",
            revision,
            &values,
            &[self.nu, self.nv],
            self.material,
        )
    }
}

/// The staged hex-block specification: exactly the arguments of
/// [`EditModel::add_hex_mesh`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct HexMeshSpec {
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    /// Extrusion vector; must satisfy `det[u, v, w] > 0`.
    w: [f64; 3],
    nu: usize,
    nv: usize,
    nw: usize,
    material: Option<MaterialId>,
}

impl HexMeshSpec {
    fn block(&self) -> MeshBox {
        MeshBox {
            origin: self.origin,
            u: self.u,
            v: self.v,
            w: self.w,
        }
    }

    fn key(&self, revision: u64) -> u64 {
        let values = [
            self.origin[0],
            self.origin[1],
            self.origin[2],
            self.u[0],
            self.u[1],
            self.u[2],
            self.v[0],
            self.v[1],
            self.v[2],
            self.w[0],
            self.w[1],
            self.w[2],
        ];
        mesh_key(
            "hex",
            revision,
            &values,
            &[self.nu, self.nv, self.nw],
            self.material,
        )
    }
}

/// The preview cache key: kind, model revision, the spec's float bits, its
/// divisions and the material.
fn mesh_key(
    kind: &str,
    revision: u64,
    values: &[f64],
    divisions: &[usize],
    material: Option<MaterialId>,
) -> u64 {
    let mut hasher = DefaultHasher::new();
    kind.hash(&mut hasher);
    revision.hash(&mut hasher);
    for value in values {
        value.to_bits().hash(&mut hasher);
    }
    for division in divisions {
        division.hash(&mut hasher);
    }
    material.map(|id| id.0).hash(&mut hasher);
    hasher.finish()
}

// ── Preview (dry run) ─────────────────────────────────────────────────

/// What one dry run produced: the report the commit *will* return, plus the
/// nodes the mesh welded onto the existing model.
#[derive(Debug, Clone, PartialEq)]
struct MeshPreviewData {
    /// `Ok` with the dry run's report, or `Err` with the model's own
    /// diagnostic (the exact text the commit would fail with).
    report: Result<MeshReport, String>,
    /// Distinct existing nodes the mesh would weld onto, sorted by id, with
    /// the positions the viewport highlights.
    reused: Vec<(NodeId, [f64; 3])>,
}

impl MeshPreviewData {
    fn error(message: impl Into<String>) -> Self {
        Self {
            report: Err(message.into()),
            reused: Vec::new(),
        }
    }
}

/// The cached preview of one dialog (egui data map).
#[derive(Debug, Clone)]
struct MeshPreviewCache {
    key: u64,
    /// How many dry runs produced an entry for this dialog.  Observable so a
    /// test can prove the cache is only invalidated by a real input change.
    computes: u64,
    data: Arc<MeshPreviewData>,
}

/// Session defaults shared by the mesh dialogs (egui data map, in memory).
#[derive(Debug, Clone, Copy)]
struct MeshDefaults {
    last_thickness: f64,
}

impl Default for MeshDefaults {
    fn default() -> Self {
        Self {
            last_thickness: MESH_DEFAULT_THICKNESS,
        }
    }
}

/// Existing nodes referenced by the elements `candidate` added on top of
/// `before` — i.e. the welded seam, recovered from the real commit path.
///
/// A node id that exists in `before` cannot have been created by the mesh
/// (fresh ids come from `next_node_id`, which is above every live id), so the
/// intersection *is* the reused set.  The positions come from the pre-edit
/// model, so they cannot drift from what the weld matched.
fn reused_shell_nodes(before: &EditModel, candidate: &EditModel) -> Vec<(NodeId, [f64; 3])> {
    let mut seen = HashSet::new();
    let mut reused = Vec::new();
    for shell in &candidate.shells()[before.n_shells()..] {
        for &id in &shell.nodes {
            if !seen.insert(id) {
                continue;
            }
            if let Some(node) = before.node(id) {
                reused.push((id, [node.x, node.y, node.z]));
            }
        }
    }
    reused.sort_by_key(|(id, _)| id.0);
    reused
}

/// The same recovery for a hex block (`solid_hex8s` only — a hex mesh never
/// adds `Tet4`s).
fn reused_hex_nodes(before: &EditModel, candidate: &EditModel) -> Vec<(NodeId, [f64; 3])> {
    let mut seen = HashSet::new();
    let mut reused = Vec::new();
    for hex in &candidate.solid_hex8s()[before.solid_hex8s().len()..] {
        for &id in &hex.nodes {
            if !seen.insert(id) {
                continue;
            }
            if let Some(node) = before.node(id) {
                reused.push((id, [node.x, node.y, node.z]));
            }
        }
    }
    reused.sort_by_key(|(id, _)| id.0);
    reused
}

/// Run the **real** shell mesh command on a clone of `model`.
fn dry_run_shell(model: &EditModel, spec: &ShellMeshSpec) -> MeshPreviewData {
    let mut candidate = model.clone();
    match candidate.add_shell_mesh(
        spec.axes(),
        spec.nu,
        spec.nv,
        spec.material,
        spec.thickness,
        spec.shear_correction,
    ) {
        Ok(report) => MeshPreviewData {
            report: Ok(report),
            reused: reused_shell_nodes(model, &candidate),
        },
        Err(error) => MeshPreviewData::error(error.message()),
    }
}

/// Run the **real** hex mesh command on a clone of `model`.
fn dry_run_hex(model: &EditModel, spec: &HexMeshSpec) -> MeshPreviewData {
    let mut candidate = model.clone();
    match candidate.add_hex_mesh(spec.block(), spec.nu, spec.nv, spec.nw, spec.material) {
        Ok(report) => MeshPreviewData {
            report: Ok(report),
            reused: reused_hex_nodes(model, &candidate),
        },
        Err(error) => MeshPreviewData::error(error.message()),
    }
}

/// The model revision the cache is keyed on (`0` with no model).
fn model_revision(app: &ViewportApp) -> u64 {
    app.project
        .model
        .as_ref()
        .map(|m| m.revision())
        .unwrap_or(0)
}

/// Cached dry run: recompute only when the spec hash *or* the model revision
/// changed.
fn ensure_preview(
    app: &ViewportApp,
    ctx: &egui::Context,
    cache_id: &str,
    key: u64,
    run: impl FnOnce(&EditModel) -> MeshPreviewData,
) -> Arc<MeshPreviewData> {
    let id = egui::Id::new(cache_id);
    if let Some(cache) = ctx.data(|d| d.get_temp::<MeshPreviewCache>(id))
        && cache.key == key
    {
        return cache.data;
    }
    let data = Arc::new(match app.project.model.as_ref() {
        Some(model) => run(model),
        None => MeshPreviewData::error("No model loaded"),
    });
    let computes = ctx
        .data(|d| d.get_temp::<MeshPreviewCache>(id))
        .map_or(1, |cache| cache.computes + 1);
    ctx.data_mut(|d| {
        d.insert_temp(
            id,
            MeshPreviewCache {
                key,
                computes,
                data: data.clone(),
            },
        )
    });
    data
}

/// The shell-grid dry run for `spec` (cached).
fn ensure_shell_preview(
    app: &ViewportApp,
    ctx: &egui::Context,
    spec: &ShellMeshSpec,
) -> Arc<MeshPreviewData> {
    let key = spec.key(model_revision(app));
    ensure_preview(app, ctx, SHELL_MESH_PREVIEW_ID, key, |model| {
        dry_run_shell(model, spec)
    })
}

/// The hex-block dry run for `spec` (cached).
fn ensure_hex_preview(
    app: &ViewportApp,
    ctx: &egui::Context,
    spec: &HexMeshSpec,
) -> Arc<MeshPreviewData> {
    let key = spec.key(model_revision(app));
    ensure_preview(app, ctx, HEX_MESH_PREVIEW_ID, key, |model| {
        dry_run_hex(model, spec)
    })
}

/// Whether the dialog's commit button is enabled for `preview`: an invalid
/// spec is shown *inside* the dialog and blocks the commit.
fn commit_enabled(preview: &MeshPreviewData) -> bool {
    preview.report.is_ok()
}

/// The "no material" note for a staged material (`None` ⇒ the note is shown
/// and committed with the same warning the shell / solid dialogs use).
fn mesh_material_note(material: Option<MaterialId>) -> Option<&'static str> {
    material.is_none().then_some(MESH_NO_MATERIAL_NOTE)
}

// ── Dialog state ──────────────────────────────────────────────────────

/// Session state of the *Mesh shell panel* dialog.
#[derive(Debug, Clone)]
struct ShellMeshDialog {
    open: bool,
    spec: ShellMeshSpec,
    /// Highlight the welded seam in the viewport.  Presentation only — it is
    /// deliberately **not** part of the preview key.
    show_seam: bool,
    /// Validation error from the last commit attempt, kept on screen.
    error: Option<String>,
    /// The no-material note as rendered by the last frame.
    note: Option<String>,
}

/// Session state of the *Mesh hex block* dialog.
#[derive(Debug, Clone)]
struct HexMeshDialog {
    open: bool,
    spec: HexMeshSpec,
    show_seam: bool,
    /// Validation error from the last commit attempt, kept on screen.
    error: Option<String>,
    /// The no-material note as rendered by the last frame.
    note: Option<String>,
}

// ── Defaults / open ───────────────────────────────────────────────────

impl ViewportApp {
    /// The material the dialogs offer: the model's first material table
    /// entry — the same rule `ui/shells.rs` and `ui/solids.rs` use (the app
    /// keeps no persisted table selection) — or `None` for an empty table.
    fn mesh_dialog_material(&self) -> Option<MaterialId> {
        self.project
            .model
            .as_ref()
            .and_then(|m| m.materials().first())
            .map(|m| m.id)
    }

    /// The documented shell-grid defaults.
    fn default_shell_mesh_spec(&self, ctx: &egui::Context) -> ShellMeshSpec {
        let defaults = ctx
            .data(|d| d.get_temp::<MeshDefaults>(egui::Id::new(MESH_DEFAULTS_ID)))
            .unwrap_or_default();
        ShellMeshSpec {
            origin: MESH_WORK_PLANE_ORIGIN,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            nu: 1,
            nv: 1,
            material: self.mesh_dialog_material(),
            thickness: defaults.last_thickness,
            shear_correction: structural_model::DEFAULT_SHEAR_CORRECTION,
        }
    }

    /// The documented hex-block defaults (same as the shell grid, plus a `w`
    /// on the positive side of `u × v` so `det[u, v, w] = +1 > 0`).
    fn default_hex_mesh_spec(&self) -> HexMeshSpec {
        HexMeshSpec {
            origin: MESH_WORK_PLANE_ORIGIN,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            w: [0.0, 0.0, 1.0],
            nu: 1,
            nv: 1,
            nw: 1,
            material: self.mesh_dialog_material(),
        }
    }

    /// Open the *Mesh shell panel* dialog with the documented defaults.
    pub(crate) fn open_shell_mesh_dialog(&mut self, ctx: &egui::Context) {
        if self.project.model.is_none() {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        }
        let spec = self.default_shell_mesh_spec(ctx);
        let dialog = ShellMeshDialog {
            open: true,
            spec,
            show_seam: true,
            error: None,
            note: mesh_material_note(spec.material).map(str::to_string),
        };
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(SHELL_MESH_DIALOG_ID), dialog));
        // Prime the cache so the seam highlight is on screen from the first
        // frame (the viewport paints before the dialogs).
        let _ = ensure_shell_preview(self, ctx, &spec);
        ctx.request_repaint();
    }

    /// Open the *Mesh hex block* dialog with the documented defaults.
    pub(crate) fn open_hex_mesh_dialog(&mut self, ctx: &egui::Context) {
        if self.project.model.is_none() {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return;
        }
        let spec = self.default_hex_mesh_spec();
        let dialog = HexMeshDialog {
            open: true,
            spec,
            show_seam: true,
            error: None,
            note: mesh_material_note(spec.material).map(str::to_string),
        };
        ctx.data_mut(|d| d.insert_temp(egui::Id::new(HEX_MESH_DIALOG_ID), dialog));
        let _ = ensure_hex_preview(self, ctx, &spec);
        ctx.request_repaint();
    }
}

// ── Commit ────────────────────────────────────────────────────────────

impl ViewportApp {
    /// Commit the shell grid: clone → apply → **one** undo step.
    ///
    /// The staged spec is dry-run first, so an invalid spec never reaches the
    /// model: the dialog keeps the specific error and the model revision does
    /// not move.
    pub(crate) fn apply_shell_mesh_dialog(&mut self, ctx: &egui::Context) -> Option<MeshReport> {
        let id = egui::Id::new(SHELL_MESH_DIALOG_ID);
        let Some(dialog) = ctx.data(|d| d.get_temp::<ShellMeshDialog>(id)) else {
            return None;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return None;
        };
        // The dry run is the same code path the commit takes.
        if let Err(message) = dry_run_shell(model, &dialog.spec).report {
            set_shell_mesh_error(ctx, message.clone());
            self.messages.push(AppMessage::error(message));
            return None;
        }
        let spec = dialog.spec;
        let mut candidate = model.clone();
        match candidate.add_shell_mesh(
            spec.axes(),
            spec.nu,
            spec.nv,
            spec.material,
            spec.thickness,
            spec.shear_correction,
        ) {
            Ok(report) => {
                self.commit_edit(candidate, shell_mesh_label(&spec));
                ctx.data_mut(|d| {
                    d.insert_temp(
                        egui::Id::new(MESH_DEFAULTS_ID),
                        MeshDefaults {
                            last_thickness: spec.thickness,
                        },
                    )
                });
                ctx.data_mut(|d| {
                    if let Some(mut dialog) = d.get_temp::<ShellMeshDialog>(id) {
                        dialog.open = false;
                        dialog.error = None;
                        dialog.note = mesh_material_note(spec.material).map(str::to_string);
                        d.insert_temp(id, dialog);
                    }
                });
                self.messages.push(AppMessage::info(mesh_commit_message(
                    &report,
                    "Quad4 shell",
                    spec.material,
                )));
                Some(report)
            }
            Err(error) => {
                let message = error.message();
                set_shell_mesh_error(ctx, message.clone());
                self.messages.push(AppMessage::error(message));
                None
            }
        }
    }

    /// Commit the hex block: clone → apply → **one** undo step.
    pub(crate) fn apply_hex_mesh_dialog(&mut self, ctx: &egui::Context) -> Option<MeshReport> {
        let id = egui::Id::new(HEX_MESH_DIALOG_ID);
        let Some(dialog) = ctx.data(|d| d.get_temp::<HexMeshDialog>(id)) else {
            return None;
        };
        let Some(model) = self.project.model.as_ref() else {
            self.messages
                .push(AppMessage::error("No model loaded".to_string()));
            return None;
        };
        if let Err(message) = dry_run_hex(model, &dialog.spec).report {
            set_hex_mesh_error(ctx, message.clone());
            self.messages.push(AppMessage::error(message));
            return None;
        }
        let spec = dialog.spec;
        let mut candidate = model.clone();
        match candidate.add_hex_mesh(spec.block(), spec.nu, spec.nv, spec.nw, spec.material) {
            Ok(report) => {
                self.commit_edit(candidate, hex_mesh_label(&spec));
                ctx.data_mut(|d| {
                    if let Some(mut dialog) = d.get_temp::<HexMeshDialog>(id) {
                        dialog.open = false;
                        dialog.error = None;
                        dialog.note = mesh_material_note(spec.material).map(str::to_string);
                        d.insert_temp(id, dialog);
                    }
                });
                self.messages.push(AppMessage::info(mesh_commit_message(
                    &report,
                    "Hex8 solid",
                    spec.material,
                )));
                Some(report)
            }
            Err(error) => {
                let message = error.message();
                set_hex_mesh_error(ctx, message.clone());
                self.messages.push(AppMessage::error(message));
                None
            }
        }
    }
}

/// The documented undo label of a committed shell grid, e.g. `Mesh 4 x 3
/// shells`.
fn shell_mesh_label(spec: &ShellMeshSpec) -> String {
    format!("Mesh {} x {} shells", spec.nu, spec.nv)
}

/// The documented undo label of a committed hex block, e.g. `Mesh 2 x 2 x 2
/// hexes`.
fn hex_mesh_label(spec: &HexMeshSpec) -> String {
    format!("Mesh {} x {} x {} hexes", spec.nu, spec.nv, spec.nw)
}

/// The message pushed after a commit: what was created, how much of it welded
/// onto the existing model, and the material warning.
fn mesh_commit_message(report: &MeshReport, element: &str, material: Option<MaterialId>) -> String {
    let material_note = if material.is_some() {
        "material assigned"
    } else {
        MESH_NO_MATERIAL_NOTE
    };
    format!(
        "Created {} {}(s): {} node(s) created, {} welded onto existing nodes ({})",
        report.elements_created, element, report.nodes_created, report.nodes_reused, material_note
    )
}

/// Record a validation error on the shell-grid dialog, keeping it open.
fn set_shell_mesh_error(ctx: &egui::Context, message: String) {
    let id = egui::Id::new(SHELL_MESH_DIALOG_ID);
    ctx.data_mut(|d| {
        if let Some(mut dialog) = d.get_temp::<ShellMeshDialog>(id) {
            dialog.error = Some(message);
            d.insert_temp(id, dialog);
        }
    });
}

/// Record a validation error on the hex-block dialog, keeping it open.
fn set_hex_mesh_error(ctx: &egui::Context, message: String) {
    let id = egui::Id::new(HEX_MESH_DIALOG_ID);
    ctx.data_mut(|d| {
        if let Some(mut dialog) = d.get_temp::<HexMeshDialog>(id) {
            dialog.error = Some(message);
            d.insert_temp(id, dialog);
        }
    });
}

// ── Drawing ───────────────────────────────────────────────────────────

/// `(id, display name)` of every material table entry.
fn material_table(app: &ViewportApp) -> Vec<(MaterialId, String)> {
    app.project
        .model
        .as_ref()
        .map(|m| {
            m.materials()
                .iter()
                .map(|mat| (mat.id, format!("Mat{} {}", mat.id.0, mat.name)))
                .collect()
        })
        .unwrap_or_default()
}

/// One `x / y / z` row of drag values; returns whether anything changed.
fn vec3_edit(ui: &mut egui::Ui, value: &mut [f64; 3]) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        for (axis, label) in ["x", "y", "z"].iter().enumerate() {
            ui.label(*label);
            changed |= ui
                .add(
                    egui::DragValue::new(&mut value[axis])
                        .speed(0.01)
                        .max_decimals(6),
                )
                .changed();
        }
    });
    changed
}

/// The material picker, including an explicit `(none)` entry.
fn material_picker(
    ui: &mut egui::Ui,
    id: &str,
    material: &mut Option<MaterialId>,
    materials: &[(MaterialId, String)],
) -> bool {
    let selected_text = material
        .and_then(|mid| materials.iter().find(|(id, _)| *id == mid))
        .map(|(_, name)| name.clone())
        .unwrap_or_else(|| "(none)".to_string());
    let mut changed = false;
    egui::ComboBox::from_id_salt(id)
        .selected_text(selected_text)
        .show_ui(ui, |ui| {
            changed |= ui.selectable_value(material, None, "(none)").changed();
            for (mid, name) in materials {
                changed |= ui.selectable_value(material, Some(*mid), name).changed();
            }
        });
    changed
}

/// The preview block: the dry-run counts, or the model's own error text.
fn show_preview(ui: &mut egui::Ui, preview: &MeshPreviewData, element: &str, text: &TextPalette) {
    ui.separator();
    ui.label(theme::header("Preview (dry run)"));
    match &preview.report {
        Ok(report) => {
            ui.label(format!(
                "{} node(s) created, {} reused (welded seam), {} {} created",
                report.nodes_created, report.nodes_reused, report.elements_created, element
            ));
            if preview.reused.is_empty() {
                ui.label(theme::small(
                    "No existing node lies inside the weld tolerance, so this mesh \
                     will be a separate structure.",
                ));
            } else {
                let ids = preview
                    .reused
                    .iter()
                    .map(|(id, _)| format!("N{}", id.0))
                    .collect::<Vec<_>>()
                    .join(", ");
                ui.label(theme::small(format!("Welded onto: {ids}")));
                ui.label(theme::small(
                    "Those nodes are highlighted in the viewport \u{2014} the new \
                     mesh is connected to what is already there.",
                ));
            }
        }
        Err(message) => {
            ui.label(egui::RichText::new(message).color(text.error));
        }
    }
}

/// Draw the *Mesh shell panel* dialog for one frame.
///
/// Called from the always-on centre workspace (`ui::workspace`), because the
/// `ViewportApp` field list is frozen and `main.rs` cannot gain a call.
pub(crate) fn show_shell_mesh_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(SHELL_MESH_DIALOG_ID);
    let Some(mut dialog) = ctx.data(|d| d.get_temp::<ShellMeshDialog>(id)) else {
        return;
    };
    if !dialog.open {
        return;
    }
    let text = TextPalette::for_theme(app.dark_mode);
    let materials = material_table(app);
    dialog.note = mesh_material_note(dialog.spec.material).map(str::to_string);

    let mut open = dialog.open;
    let mut cancel = false;
    let mut submitted = false;
    egui::Window::new("Mesh shell panel")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(400.0)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label("A parallelogram filled with a regular nu \u{d7} nv grid of Quad4 shells.");
            ui.label(theme::small(
                "u and v are the edge vectors of the WHOLE region (origin \u{2192} \
                 origin + u + v), not of one element.",
            ));
            let mut changed = false;
            egui::Grid::new("shell_mesh_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Origin:");
                    changed |= vec3_edit(ui, &mut dialog.spec.origin);
                    ui.end_row();
                    ui.label("u:");
                    changed |= vec3_edit(ui, &mut dialog.spec.u);
                    ui.end_row();
                    ui.label("v:");
                    changed |= vec3_edit(ui, &mut dialog.spec.v);
                    ui.end_row();
                    ui.label("Divisions:");
                    ui.horizontal(|ui| {
                        ui.label("u");
                        changed |= ui
                            .add(egui::DragValue::new(&mut dialog.spec.nu).range(1..=1000))
                            .changed();
                        ui.label("v");
                        changed |= ui
                            .add(egui::DragValue::new(&mut dialog.spec.nv).range(1..=1000))
                            .changed();
                    });
                    ui.end_row();
                    ui.label("Material:");
                    changed |= material_picker(
                        ui,
                        "shell_mesh_material",
                        &mut dialog.spec.material,
                        &materials,
                    );
                    ui.end_row();
                    ui.label("Thickness:");
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut dialog.spec.thickness)
                                .speed(0.001)
                                .range(1e-6..=100.0)
                                .suffix(" m"),
                        )
                        .changed();
                    ui.end_row();
                    ui.label("Shear correction:");
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut dialog.spec.shear_correction)
                                .speed(0.01)
                                .range(1e-6..=1.0)
                                .fixed_decimals(3),
                        )
                        .changed();
                    ui.end_row();
                });
            if changed {
                dialog.error = None;
            }
            ui.label(theme::small(
                "Cells are wound counter-clockwise seen from normalize(u \u{d7} v), \
                 so a positive pressure acts along +u \u{d7} v.",
            ));
            if let Some(note) = &dialog.note {
                ui.label(egui::RichText::new(note).color(text.stale));
            }
            ui.checkbox(&mut dialog.show_seam, "Highlight reused (seam) nodes");

            let preview = ensure_shell_preview(app, ctx, &dialog.spec);
            show_preview(ui, &preview, "shell", &text);
            if let Some(error) = &dialog.error {
                ui.label(egui::RichText::new(error).color(text.error));
            }

            ui.horizontal(|ui| {
                if ui
                    .add_enabled(commit_enabled(&preview), egui::Button::new("Create mesh"))
                    .clicked()
                {
                    // Hand the *edited* spec to the commit: the dialog state in
                    // the data map is one frame behind the widgets otherwise.
                    ctx.data_mut(|d| d.insert_temp(id, dialog.clone()));
                    submitted = true;
                    let _ = app.apply_shell_mesh_dialog(ctx);
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
        });

    if submitted {
        // `apply_shell_mesh_dialog` wrote the authoritative state (closed on
        // success, with the specific error on failure).
        return;
    }
    if !open || cancel {
        dialog.open = false;
    }
    ctx.data_mut(|d| d.insert_temp(id, dialog));
}

/// Draw the *Mesh hex block* dialog for one frame.
pub(crate) fn show_hex_mesh_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(HEX_MESH_DIALOG_ID);
    let Some(mut dialog) = ctx.data(|d| d.get_temp::<HexMeshDialog>(id)) else {
        return;
    };
    if !dialog.open {
        return;
    }
    let text = TextPalette::for_theme(app.dark_mode);
    let materials = material_table(app);
    dialog.note = mesh_material_note(dialog.spec.material).map(str::to_string);

    let mut open = dialog.open;
    let mut cancel = false;
    let mut submitted = false;
    egui::Window::new("Mesh hex block")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(420.0)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label(
                "A parallelepiped filled with a regular nu \u{d7} nv \u{d7} nw grid of \
                 Hex8 solids.",
            );
            ui.label(theme::small(
                "u, v and w are the edge vectors of the WHOLE block (origin \u{2192} \
                 origin + u + v + w), not of one element.",
            ));
            let mut changed = false;
            egui::Grid::new("hex_mesh_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Origin:");
                    changed |= vec3_edit(ui, &mut dialog.spec.origin);
                    ui.end_row();
                    ui.label("u:");
                    changed |= vec3_edit(ui, &mut dialog.spec.u);
                    ui.end_row();
                    ui.label("v:");
                    changed |= vec3_edit(ui, &mut dialog.spec.v);
                    ui.end_row();
                    ui.label("w:");
                    ui.horizontal(|ui| {
                        changed |= vec3_edit(ui, &mut dialog.spec.w);
                        if ui
                            .button("Reverse w")
                            .on_hover_text("Negate w so it points to the +u \u{d7} v side")
                            .clicked()
                        {
                            dialog.spec.w =
                                [-dialog.spec.w[0], -dialog.spec.w[1], -dialog.spec.w[2]];
                            changed = true;
                        }
                    });
                    ui.end_row();
                    ui.label("Divisions:");
                    ui.horizontal(|ui| {
                        for (label, divisions) in [
                            ("u", &mut dialog.spec.nu),
                            ("v", &mut dialog.spec.nv),
                            ("w", &mut dialog.spec.nw),
                        ] {
                            ui.label(label);
                            changed |= ui
                                .add(egui::DragValue::new(divisions).range(1..=1000))
                                .changed();
                        }
                    });
                    ui.end_row();
                    ui.label("Material:");
                    changed |= material_picker(
                        ui,
                        "hex_mesh_material",
                        &mut dialog.spec.material,
                        &materials,
                    );
                    ui.end_row();
                });
            if changed {
                dialog.error = None;
            }

            // The positive-volume rule, stated inline next to the value that
            // decides it.
            let det = det3(dialog.spec.u, dialog.spec.v, dialog.spec.w);
            let rule = format!(
                "det[u, v, w] = {det:.6} \u{2014} must be > 0 so every hex has \
                 positive volume (w points to the +u \u{d7} v side)."
            );
            if det.is_finite() && det > 0.0 {
                ui.label(theme::small(rule));
            } else {
                ui.label(egui::RichText::new(rule).color(text.error));
            }
            if let Some(note) = &dialog.note {
                ui.label(egui::RichText::new(note).color(text.stale));
            }
            ui.checkbox(&mut dialog.show_seam, "Highlight reused (seam) nodes");

            let preview = ensure_hex_preview(app, ctx, &dialog.spec);
            show_preview(ui, &preview, "hex", &text);
            if let Some(error) = &dialog.error {
                ui.label(egui::RichText::new(error).color(text.error));
            }

            ui.horizontal(|ui| {
                if ui
                    .add_enabled(commit_enabled(&preview), egui::Button::new("Create mesh"))
                    .clicked()
                {
                    ctx.data_mut(|d| d.insert_temp(id, dialog.clone()));
                    submitted = true;
                    let _ = app.apply_hex_mesh_dialog(ctx);
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
        });

    if submitted {
        return;
    }
    if !open || cancel {
        dialog.open = false;
    }
    ctx.data_mut(|d| d.insert_temp(id, dialog));
}

/// Scalar triple product `u · (v × w)`.
fn det3(u: [f64; 3], v: [f64; 3], w: [f64; 3]) -> f64 {
    let cross = [
        v[1] * w[2] - v[2] * w[1],
        v[2] * w[0] - v[0] * w[2],
        v[0] * w[1] - v[1] * w[0],
    ];
    u[0] * cross[0] + u[1] * cross[1] + u[2] * cross[2]
}

// ── Viewport highlight ────────────────────────────────────────────────

/// Draw the welded seam of whichever mesh dialog is open.
///
/// The positions come from the same cached dry run the dialog shows, so the
/// dots are exactly the node ids the next commit will reuse — the honest
/// signal that the new mesh connects to the existing structure.
pub(crate) fn paint_seam_nodes(
    app: &ViewportApp,
    painter: &egui::Painter,
    rect: egui::Rect,
    color: egui::Color32,
) {
    let w = rect.width() as f64;
    let h = rect.height() as f64;
    if w < 10.0 || h < 10.0 {
        return;
    }
    let ctx = painter.ctx();

    let mut seams: Vec<[f64; 3]> = Vec::new();
    if let Some(dialog) =
        ctx.data(|d| d.get_temp::<ShellMeshDialog>(egui::Id::new(SHELL_MESH_DIALOG_ID)))
        && dialog.open
        && dialog.show_seam
        && let Some(cache) =
            ctx.data(|d| d.get_temp::<MeshPreviewCache>(egui::Id::new(SHELL_MESH_PREVIEW_ID)))
    {
        seams.extend(cache.data.reused.iter().map(|(_, position)| *position));
    }
    if let Some(dialog) =
        ctx.data(|d| d.get_temp::<HexMeshDialog>(egui::Id::new(HEX_MESH_DIALOG_ID)))
        && dialog.open
        && dialog.show_seam
        && let Some(cache) =
            ctx.data(|d| d.get_temp::<MeshPreviewCache>(egui::Id::new(HEX_MESH_PREVIEW_ID)))
    {
        seams.extend(cache.data.reused.iter().map(|(_, position)| *position));
    }

    for position in seams {
        let Some(point) = app.camera.project(position, w, h) else {
            continue;
        };
        let centre = egui::pos2(rect.min.x + point.x as f32, rect.min.y + point.y as f32);
        painter.circle_filled(centre, 6.0, color);
        painter.circle_stroke(centre, 9.5, egui::Stroke::new(1.5_f32, color));
    }
}

// ── Tests ─────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::super::commands::{Command, CommandCategory, search};
    use super::*;
    use viewport_poc::persistence;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    fn app_with(model: EditModel) -> ViewportApp {
        let mut app = empty_app();
        app.project.load_model("test".to_string(), model);
        app.rebuild_scene();
        app
    }

    /// An empty model (no nodes) with one steel material entry.
    fn steel_model() -> (EditModel, MaterialId) {
        let mut model = EditModel::new();
        let steel = model.add_material("Steel", 200e9, 80e9, 7850.0).unwrap();
        (model, steel)
    }

    /// Two nodes 100 m away joined by a member: a scene with sane bounds that
    /// no mesh laid out at the work-plane origin can weld onto.
    fn far_model() -> EditModel {
        let mut model = EditModel::new();
        let a = model.add_node(100.0, 0.0, 0.0).unwrap();
        let b = model.add_node(101.0, 0.0, 0.0).unwrap();
        model.add_member(a, b).unwrap();
        model
    }

    fn shell_spec(nu: usize, nv: usize) -> ShellMeshSpec {
        ShellMeshSpec {
            origin: MESH_WORK_PLANE_ORIGIN,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            nu,
            nv,
            material: None,
            thickness: MESH_DEFAULT_THICKNESS,
            shear_correction: structural_model::DEFAULT_SHEAR_CORRECTION,
        }
    }

    fn hex_spec(nu: usize, nv: usize, nw: usize) -> HexMeshSpec {
        HexMeshSpec {
            origin: MESH_WORK_PLANE_ORIGIN,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            w: [0.0, 0.0, 1.0],
            nu,
            nv,
            nw,
            material: None,
        }
    }

    fn seed_shell(ctx: &egui::Context, spec: ShellMeshSpec) {
        ctx.data_mut(|d| {
            d.insert_temp(
                egui::Id::new(SHELL_MESH_DIALOG_ID),
                ShellMeshDialog {
                    open: true,
                    spec,
                    show_seam: true,
                    error: None,
                    note: mesh_material_note(spec.material).map(str::to_string),
                },
            )
        });
    }

    fn seed_hex(ctx: &egui::Context, spec: HexMeshSpec) {
        ctx.data_mut(|d| {
            d.insert_temp(
                egui::Id::new(HEX_MESH_DIALOG_ID),
                HexMeshDialog {
                    open: true,
                    spec,
                    show_seam: true,
                    error: None,
                    note: mesh_material_note(spec.material).map(str::to_string),
                },
            )
        });
    }

    fn shell_dialog(ctx: &egui::Context) -> ShellMeshDialog {
        ctx.data(|d| d.get_temp::<ShellMeshDialog>(egui::Id::new(SHELL_MESH_DIALOG_ID)))
            .expect("the shell mesh dialog state is in the data map")
    }

    fn hex_dialog(ctx: &egui::Context) -> HexMeshDialog {
        ctx.data(|d| d.get_temp::<HexMeshDialog>(egui::Id::new(HEX_MESH_DIALOG_ID)))
            .expect("the hex mesh dialog state is in the data map")
    }

    /// How many dry runs the cache for `cache_id` has performed.
    fn computes(ctx: &egui::Context, cache_id: &str) -> u64 {
        ctx.data(|d| d.get_temp::<MeshPreviewCache>(egui::Id::new(cache_id)))
            .map_or(0, |cache| cache.computes)
    }

    /// One real frame of the centre workspace (viewport + dialogs).
    fn run_frame(app: &mut ViewportApp, ctx: &egui::Context) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            super::super::workspace::show_center_workspace(app, ctx);
        });
    }

    fn last_message(app: &ViewportApp) -> String {
        app.messages.last().expect("no message").text.clone()
    }

    // ── 1. Documented defaults ───────────────────────────────────────────

    #[test]
    fn mesh_dialog_defaults() {
        let ctx = egui::Context::default();
        let (model, steel) = steel_model();
        let mut app = app_with(model);

        app.execute_command(Command::CreateShellMesh, &ctx);
        let dialog = shell_dialog(&ctx);
        assert!(dialog.open, "the command opens the dialog");
        assert_eq!(dialog.spec.origin, [0.0, 0.0, 0.0], "work plane origin");
        assert_eq!(dialog.spec.origin, MESH_WORK_PLANE_ORIGIN);
        assert_eq!(dialog.spec.u, [1.0, 0.0, 0.0]);
        assert_eq!(dialog.spec.v, [0.0, 1.0, 0.0]);
        assert_eq!((dialog.spec.nu, dialog.spec.nv), (1, 1));
        assert_eq!(dialog.spec.thickness, MESH_DEFAULT_THICKNESS);
        assert_eq!(dialog.spec.thickness, 0.1, "0.1 m fallback");
        assert_eq!(
            dialog.spec.shear_correction,
            structural_model::DEFAULT_SHEAR_CORRECTION
        );
        assert_eq!(dialog.spec.shear_correction, 5.0 / 6.0);
        assert_eq!(
            dialog.spec.material,
            Some(steel),
            "the current material table entry"
        );
        assert!(dialog.show_seam, "the seam is highlighted by default");

        app.execute_command(Command::CreateHexMesh, &ctx);
        let hex = hex_dialog(&ctx);
        assert!(hex.open);
        assert_eq!(hex.spec.origin, MESH_WORK_PLANE_ORIGIN);
        assert_eq!(hex.spec.u, [1.0, 0.0, 0.0]);
        assert_eq!(hex.spec.v, [0.0, 1.0, 0.0]);
        assert_eq!(hex.spec.w, [0.0, 0.0, 1.0], "w on the +u × v side");
        assert_eq!((hex.spec.nu, hex.spec.nv, hex.spec.nw), (1, 1, 1));
        assert_eq!(hex.spec.material, Some(steel));
        assert_eq!(
            det3(hex.spec.u, hex.spec.v, hex.spec.w),
            1.0,
            "the default block satisfies det[u, v, w] > 0"
        );

        // An empty material table offers "(none)".
        let mut plain = app_with(EditModel::new());
        plain.execute_command(Command::CreateShellMesh, &ctx);
        assert_eq!(shell_dialog(&ctx).spec.material, None);

        // Session memory: the last thickness wins on the next open.
        let mut spec = shell_spec(2, 2);
        spec.thickness = 0.025;
        seed_shell(&ctx, spec);
        let _ = plain.apply_shell_mesh_dialog(&ctx);
        plain.execute_command(Command::CreateShellMesh, &ctx);
        assert_eq!(
            shell_dialog(&ctx).spec.thickness,
            0.025,
            "the dialog defaults to the last thickness used"
        );
    }

    // ── 2. The preview is the commit's own report ────────────────────────

    #[test]
    fn preview_report_matches_commit() {
        let ctx = egui::Context::default();
        let mut app = app_with(EditModel::new());
        let spec = shell_spec(4, 3);
        seed_shell(&ctx, spec);

        let preview = ensure_shell_preview(&app, &ctx, &spec);
        let Ok(expected) = preview.report.clone() else {
            panic!("the preview refused a valid spec: {:?}", preview.report);
        };
        assert_eq!(
            expected,
            MeshReport {
                nodes_created: 20,
                nodes_reused: 0,
                elements_created: 12,
            },
            "5 × 4 grid nodes, 4 × 3 cells"
        );

        let committed = app
            .apply_shell_mesh_dialog(&ctx)
            .expect("the commit succeeds");
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_shells(), 12);
        assert_eq!(model.n_nodes(), 20);
        assert_eq!(
            committed, expected,
            "the commit returns exactly the report the preview predicted"
        );
        assert_eq!(
            app.history.next_undo_label(),
            Some("Mesh 4 x 3 shells"),
            "the documented label form"
        );

        // Same for the hex block: 3 × 2 × 2 cells ⇒ 27 nodes, 8 hexes.  It is
        // placed clear of the shell grid so it welds onto nothing.
        let mut hex = hex_spec(2, 2, 2);
        hex.origin = [5.0, 0.0, 0.0];
        seed_hex(&ctx, hex);
        let preview = ensure_hex_preview(&app, &ctx, &hex);
        let Ok(expected) = preview.report.clone() else {
            panic!("the preview refused a valid block: {:?}", preview.report);
        };
        assert_eq!(
            expected,
            MeshReport {
                nodes_created: 27,
                nodes_reused: 0,
                elements_created: 8,
            }
        );
        let committed = app
            .apply_hex_mesh_dialog(&ctx)
            .expect("the commit succeeds");
        assert_eq!(committed, expected);
        assert_eq!(app.history.next_undo_label(), Some("Mesh 2 x 2 x 2 hexes"));
        assert_eq!(app.project.model.as_ref().unwrap().n_solids(), 8);
    }

    // ── 3. The welded seam, by id ────────────────────────────────────────

    #[test]
    fn preview_reports_reuse_on_adjacent_mesh() {
        let ctx = egui::Context::default();
        let mut model = EditModel::new();
        // An existing 2 × 1 panel spanning x ∈ [0, 2], y ∈ [0, 1].
        model
            .add_shell_mesh(
                MeshAxes {
                    origin: [0.0, 0.0, 0.0],
                    u: [2.0, 0.0, 0.0],
                    v: [0.0, 1.0, 0.0],
                },
                2,
                1,
                None,
                0.01,
                structural_model::DEFAULT_SHEAR_CORRECTION,
            )
            .unwrap();
        let mut app = app_with(model);

        // The new panel starts exactly on the existing right edge (x = 2).
        let spec = ShellMeshSpec {
            origin: [2.0, 0.0, 0.0],
            u: [2.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
            nu: 2,
            nv: 1,
            material: None,
            thickness: 0.01,
            shear_correction: structural_model::DEFAULT_SHEAR_CORRECTION,
        };
        seed_shell(&ctx, spec);
        let preview = ensure_shell_preview(&app, &ctx, &spec);
        let report = preview.report.clone().expect("a valid adjacent mesh");
        assert!(
            report.nodes_reused > 0,
            "the adjacent mesh must weld onto the seam: {report:?}"
        );

        let model = app.project.model.as_ref().unwrap();
        let mut expected: Vec<NodeId> = model
            .nodes()
            .iter()
            .filter(|node| (node.x - 2.0).abs() < 1e-12)
            .map(|node| node.id)
            .collect();
        expected.sort_by_key(|id| id.0);
        assert_eq!(expected.len(), 2, "the seam is two nodes (y = 0, y = 1)");
        assert_eq!(
            preview
                .reused
                .iter()
                .map(|(id, _)| *id)
                .collect::<Vec<NodeId>>(),
            expected,
            "the highlighted set is exactly the seam nodes, by id"
        );
        assert_eq!(
            preview.reused.len(),
            report.nodes_reused,
            "the highlight and the report agree on the reuse count"
        );
        for (id, position) in &preview.reused {
            let node = model.node(*id).expect("a welded id exists already");
            assert_eq!(*position, [node.x, node.y, node.z]);
            assert!((position[0] - 2.0).abs() < 1e-12, "on the seam plane");
        }
        // Nothing that does not exist yet is highlighted.
        assert!(
            preview
                .reused
                .iter()
                .all(|(id, _)| model.node(*id).is_some())
        );
        // Committing reproduces the previewed reuse.
        let committed = app
            .apply_shell_mesh_dialog(&ctx)
            .expect("the commit succeeds");
        assert_eq!(committed, report, "the commit reuses the same seam nodes");
    }

    // ── 4. The dry run is cached ─────────────────────────────────────────

    #[test]
    fn preview_is_cached_until_inputs_change() {
        let ctx = egui::Context::default();
        let mut app = app_with(far_model());
        let spec = shell_spec(2, 2);
        seed_shell(&ctx, spec);

        let first = ensure_shell_preview(&app, &ctx, &spec);
        let second = ensure_shell_preview(&app, &ctx, &spec);
        assert!(Arc::ptr_eq(&first, &second), "the same report is reused");
        assert_eq!(computes(&ctx, SHELL_MESH_PREVIEW_ID), 1);

        // A presentation-only change (the seam highlight) is not an input.
        ctx.data_mut(|d| {
            let mut dialog = d
                .get_temp::<ShellMeshDialog>(egui::Id::new(SHELL_MESH_DIALOG_ID))
                .expect("seeded");
            dialog.show_seam = false;
            d.insert_temp(egui::Id::new(SHELL_MESH_DIALOG_ID), dialog);
        });
        run_frame(&mut app, &ctx);
        assert_eq!(
            computes(&ctx, SHELL_MESH_PREVIEW_ID),
            1,
            "toggling the highlight must not rerun the dry run"
        );
        assert!(
            Arc::ptr_eq(&ensure_shell_preview(&app, &ctx, &spec), &first),
            "the cached report survives the frame"
        );

        // A real input change does rerun it.
        ctx.data_mut(|d| {
            let mut dialog = d
                .get_temp::<ShellMeshDialog>(egui::Id::new(SHELL_MESH_DIALOG_ID))
                .expect("seeded");
            dialog.spec.nu = 3;
            d.insert_temp(egui::Id::new(SHELL_MESH_DIALOG_ID), dialog);
        });
        run_frame(&mut app, &ctx);
        assert_eq!(
            computes(&ctx, SHELL_MESH_PREVIEW_ID),
            2,
            "changing nu invalidates the cache"
        );

        // A model edit (revision bump) does too.
        app.project
            .model
            .as_mut()
            .unwrap()
            .add_node(-50.0, 0.0, 0.0)
            .unwrap();
        run_frame(&mut app, &ctx);
        assert_eq!(
            computes(&ctx, SHELL_MESH_PREVIEW_ID),
            3,
            "a new model revision invalidates the cache"
        );
    }

    // ── 5. One undo step per mesh ────────────────────────────────────────

    #[test]
    fn commit_is_one_undo_step() {
        let ctx = egui::Context::default();
        let (model, steel) = steel_model();
        let mut app = app_with(model);
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        let mut spec = shell_spec(4, 3);
        spec.material = Some(steel);
        seed_shell(&ctx, spec);
        let _ = app.apply_shell_mesh_dialog(&ctx);
        assert_eq!(app.history.undo_depth(), 1, "the mesh is one undo step");
        assert_eq!(app.history.next_undo_label(), Some("Mesh 4 x 3 shells"));
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.n_nodes(), 20);
            assert_eq!(model.n_shells(), 12);
        }

        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_nodes(), 0, "one undo removes every node");
        assert_eq!(model.n_shells(), 0, "and every element");
        assert_eq!(
            model.fingerprint(),
            fingerprint,
            "the model is exactly the pre-mesh one"
        );
        assert_eq!(app.history.undo_depth(), 0);

        // The hex block behaves the same way.
        let hex = hex_spec(2, 2, 2);
        seed_hex(&ctx, hex);
        let before = app.project.model.as_ref().unwrap().fingerprint();
        let _ = app.apply_hex_mesh_dialog(&ctx);
        assert_eq!(app.history.undo_depth(), 1);
        assert_eq!(app.history.next_undo_label(), Some("Mesh 2 x 2 x 2 hexes"));
        {
            let model = app.project.model.as_ref().unwrap();
            assert_eq!(model.n_nodes(), 27);
            assert_eq!(model.n_solids(), 8);
        }
        app.do_undo();
        let model = app.project.model.as_ref().unwrap();
        assert_eq!((model.n_nodes(), model.n_solids()), (0, 0));
        assert_eq!(model.fingerprint(), before);
    }

    // ── 6. An invalid spec never reaches the model ───────────────────────

    #[test]
    fn invalid_spec_blocks_commit() {
        let ctx = egui::Context::default();
        let mut app = app_with(far_model());
        let revision = app.project.model.as_ref().unwrap().revision();
        let far_fingerprint = app.project.model.as_ref().unwrap().fingerprint();

        // Parallel u / v: no plane, so no mesh.
        let mut spec = shell_spec(2, 2);
        spec.v = [1.0, 0.0, 0.0];
        seed_shell(&ctx, spec);
        let preview = ensure_shell_preview(&app, &ctx, &spec);
        let Err(message) = preview.report.clone() else {
            panic!("parallel u/v must be refused");
        };
        assert!(
            message.contains("parallel"),
            "the specific diagnostic must be shown: {message}"
        );
        assert!(!commit_enabled(&preview), "the commit button is disabled");
        run_frame(&mut app, &ctx);
        assert_eq!(
            computes(&ctx, SHELL_MESH_PREVIEW_ID),
            1,
            "the frame drew the cached error"
        );
        let _ = app.apply_shell_mesh_dialog(&ctx);
        assert!(
            shell_dialog(&ctx)
                .error
                .as_deref()
                .is_some_and(|error| error.contains("parallel")),
            "the dialog keeps the specific error"
        );
        assert_eq!(
            app.project.model.as_ref().unwrap().revision(),
            revision,
            "a refused spec must not bump the revision"
        );
        assert_eq!(app.project.model.as_ref().unwrap().n_shells(), 0);
        assert_eq!(app.history.undo_depth(), 0, "a refusal is not an undo step");

        // Inverted w: det[u, v, w] < 0.
        let mut hex = hex_spec(2, 2, 2);
        hex.w = [0.0, 0.0, -1.0];
        seed_hex(&ctx, hex);
        assert!(det3(hex.u, hex.v, hex.w) < 0.0);
        let preview = ensure_hex_preview(&app, &ctx, &hex);
        let Err(message) = preview.report.clone() else {
            panic!("an inverted block must be refused");
        };
        assert!(
            message.contains("inverted"),
            "the det rule must be named: {message}"
        );
        assert!(!commit_enabled(&preview));
        let _ = app.apply_hex_mesh_dialog(&ctx);
        assert!(
            hex_dialog(&ctx)
                .error
                .as_deref()
                .is_some_and(|error| error.contains("inverted"))
        );
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.revision(), revision);
        assert_eq!(model.n_solids(), 0);
        assert_eq!(model.fingerprint(), far_fingerprint);
        assert_eq!(app.history.undo_depth(), 0);
    }

    // ── 7. "None" stays none and says so ─────────────────────────────────

    #[test]
    fn no_material_leaves_it_none_and_warns() {
        let ctx = egui::Context::default();
        let mut app = app_with(EditModel::new());
        let spec = shell_spec(2, 2);
        seed_shell(&ctx, spec);

        run_frame(&mut app, &ctx);
        assert_eq!(
            shell_dialog(&ctx).note.as_deref(),
            Some(MESH_NO_MATERIAL_NOTE),
            "the dialog shows the no-material note"
        );
        assert!(MESH_NO_MATERIAL_NOTE.contains("analysis will refuse"));

        let _ = app.apply_shell_mesh_dialog(&ctx);
        let model = app.project.model.as_ref().unwrap();
        assert_eq!(model.n_shells(), 4);
        assert!(
            model
                .shells()
                .iter()
                .all(|shell| shell.material_id.is_none()),
            "no material is invented"
        );
        assert!(
            last_message(&app).contains("analysis will refuse"),
            "the commit message repeats the warning: {}",
            last_message(&app)
        );
        // The analysis refuses rather than guessing E / ν.
        let error = model.to_frame_model().expect_err("no material to solve");
        assert!(error.message().contains("has no material"));
    }

    // ── 8. Both commands are reachable ───────────────────────────────────

    #[test]
    fn mesh_commands_are_reachable() {
        let ctx = egui::Context::default();
        let mut app = empty_app();

        for (command, id) in [
            (Command::CreateShellMesh, "edit.mesh_shell"),
            (Command::CreateHexMesh, "edit.mesh_hex"),
        ] {
            assert!(
                Command::ALL.contains(&command),
                "{command:?} must be in the single registry"
            );
            assert_eq!(command.id(), id);
            assert_eq!(command.category(), CommandCategory::Edit);
            assert!(command.label().contains("Mesh"));
            assert!(
                search("mesh").contains(&command),
                "the palette must find {command:?}"
            );
            // Documented rule: a loaded model, no selection needed.
            assert!(!app.command_is_enabled(command), "no model ⇒ disabled");
            assert_eq!(
                app.command_disabled_reason(command),
                Some("No model loaded")
            );
        }

        app.project.load_model("test".to_string(), EditModel::new());
        app.rebuild_scene();
        for command in [Command::CreateShellMesh, Command::CreateHexMesh] {
            assert!(
                app.command_is_enabled(command),
                "{command:?} needs only a model"
            );
        }

        // Dispatch opens the dialogs (the menu / palette path ends here).
        app.execute_command(Command::CreateShellMesh, &ctx);
        assert!(shell_dialog(&ctx).open);
        app.execute_command(Command::CreateHexMesh, &ctx);
        assert!(hex_dialog(&ctx).open);
    }
}
