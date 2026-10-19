//! Task Pane — floating **Table Window** (MIDAS Gen NX operation model).
//!
//! Gen NX's Task Pane is a spreadsheet-like input / result window that can be
//! floated anywhere in the workspace; the Tree Menu's *Tables Tree* invokes it.
//! This module is that window: a category selector over the **input** tables
//! (nodes / elements / supports / loads) and the **result** tables
//! (displacements / reactions / member forces).  Result tables are read-only;
//! the **Nodes** input table is editable in place — each committed cell edit
//! goes through the single undoable edit path
//! ([`ViewportApp::commit_edit`](crate::ViewportApp)), so it is a normal,
//! undoable engineering edit that invalidates any current analysis.  The other
//! input tables are still read-only (a later slice).
//!
//! # Why a floating window
//!
//! The centre is module-driven and always shows the 3-D viewport, and the
//! output dock is centre-scoped; a Task Pane must disturb neither.  Like the
//! custom-section calculator, it is a plain [`egui::Window`] drawn from
//! `main.rs`, and its state lives in egui's **data map** (the established
//! workaround for the frozen [`ViewportApp`](crate::ViewportApp) field list),
//! so nothing is added to the app struct.

use egui;

use structural_analysis::{Dof3D, FrameAnalysisResult3D};
use viewport_poc::app_state::{AnalysisStatus, DesignOutcome, ModelSummary};
use viewport_poc::edit_model::{EditModel, NodeId};
use viewport_poc::i18n::{Lang, t};

use super::fmt;
use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Data-map key holding the whole window state.
const TABLE_ID: &str = "task_pane_table_window";

/// The tables offered by the Task Pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TableKind {
    /// Node coordinates (input).
    #[default]
    Nodes,
    /// Member connectivity (input).
    Elements,
    /// Support conditions (input).
    Supports,
    /// Nodal and member loads (input).
    Loads,
    /// Nodal displacements (result).
    Displacements,
    /// Support reactions (result).
    Reactions,
    /// Member end forces (result).
    MemberForces,
    /// Elastic links and grounded springs (input, with forces when solved).
    Connectors,
    /// Steel member design checks (result + design settings).
    SteelDesign,
    /// Reinforced-concrete member design checks (result + design settings).
    ConcreteDesign,
}

impl TableKind {
    /// All tables in display order.
    pub const ALL: [TableKind; 10] = [
        TableKind::Nodes,
        TableKind::Elements,
        TableKind::Supports,
        TableKind::Loads,
        TableKind::Displacements,
        TableKind::Reactions,
        TableKind::MemberForces,
        TableKind::Connectors,
        TableKind::SteelDesign,
        TableKind::ConcreteDesign,
    ];

    /// i18n key for the table name.
    pub const fn key(self) -> &'static str {
        match self {
            TableKind::Nodes => "table.nodes",
            TableKind::Elements => "table.elements",
            TableKind::Supports => "table.supports",
            TableKind::Loads => "table.loads",
            TableKind::Displacements => "table.displacements",
            TableKind::Reactions => "table.reactions",
            TableKind::MemberForces => "table.member_forces",
            TableKind::Connectors => "table.connectors",
            TableKind::SteelDesign => "table.steel_design",
            TableKind::ConcreteDesign => "table.concrete_design",
        }
    }

    /// Localised table name.
    pub fn label(self, lang: Lang) -> &'static str {
        t(lang, self.key())
    }

    /// Result tables need a solved analysis result.
    pub const fn is_result(self) -> bool {
        matches!(
            self,
            TableKind::Displacements
                | TableKind::Reactions
                | TableKind::MemberForces
                | TableKind::SteelDesign
                | TableKind::ConcreteDesign
        )
    }
}

/// The window's state (open flag + selected table).
#[derive(Clone)]
struct TableState {
    open: bool,
    kind: TableKind,
}

impl Default for TableState {
    fn default() -> Self {
        Self {
            open: false,
            kind: TableKind::Nodes,
        }
    }
}

/// Open the Task Pane, selecting `kind`.
///
/// Reusable by any caller with a [`egui::Context`] (the Tree Menu's Tables
/// Tree and, later, the command palette), so there is one window and one state.
pub fn open_table(ctx: &egui::Context, kind: TableKind) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(TABLE_ID);
        let mut state = d.get_temp::<TableState>(id).unwrap_or_default();
        state.open = true;
        state.kind = kind;
        d.insert_temp(id, state);
    });
    ctx.request_repaint();
}

/// Close the window, keeping the last selected table for the next open.
pub fn close_table(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        let id = egui::Id::new(TABLE_ID);
        if let Some(mut state) = d.get_temp::<TableState>(id) {
            state.open = false;
            d.insert_temp(id, state);
        }
    });
}

/// Draw the Task Pane window for one frame (a no-op until first opened).
pub fn show_table_window(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(TABLE_ID);
    let Some(mut state) = ctx.data(|d| d.get_temp::<TableState>(id)) else {
        return;
    };
    if !state.open {
        return;
    }

    let lang = app.lang;
    let text = TextPalette::for_theme(app.dark_mode);

    let mut open = state.open;
    let mut close_requested = false;
    egui::Window::new(t(lang, "table.title"))
        .open(&mut open)
        .resizable(true)
        .collapsible(false)
        .vscroll(true)
        .hscroll(true)
        .default_width(720.0)
        .default_height(460.0)
        .min_width(360.0)
        .min_height(220.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(t(lang, "table.section"));
                egui::ComboBox::from_id_salt("task_pane_table_kind")
                    .selected_text(state.kind.label(lang))
                    .show_ui(ui, |ui| {
                        for kind in TableKind::ALL {
                            ui.selectable_value(&mut state.kind, kind, kind.label(lang));
                        }
                    });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button(t(lang, "table.close")).clicked() {
                        close_requested = true;
                    }
                });
            });
            ui.separator();
            table_body(app, ui, state.kind, text, lang);
        });
    state.open = open && !close_requested;

    ctx.data_mut(|d| d.insert_temp(id, state));
    if close_requested {
        close_table(ctx);
    }
}

/// Draw the selected table (or the honest "no model / no result" notice).
fn table_body(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    kind: TableKind,
    text: TextPalette,
    lang: Lang,
) {
    let Some(model) = app.project.model.as_ref() else {
        ui.label(egui::RichText::new(t(lang, "table.no_model")).color(text.help));
        return;
    };

    // A short header repeats the headline status so the pane is self-describing.
    let summary = ModelSummary::from_model(model);
    ui.label(
        theme::small(format!(
            "{} node(s) \u{b7} {} member(s) \u{b7} {}",
            summary.n_nodes,
            summary.n_members,
            match app.project.analysis_status() {
                AnalysisStatus::Current => "analysis current",
                AnalysisStatus::Stale => "analysis STALE \u{2014} re-run",
                AnalysisStatus::Failed => "analysis FAILED",
                AnalysisStatus::NeverSolved => "analysis not run",
            }
        ))
        .color(text.help),
    );
    ui.separator();

    if kind.is_result() {
        let Some(result) = app.analysis_result() else {
            ui.label(egui::RichText::new(t(lang, "table.no_result")).color(text.stale));
            return;
        };
        match kind {
            TableKind::Displacements => displacements_grid(ui, app, model, result),
            TableKind::Reactions => reactions_grid(ui, app, model, result),
            TableKind::MemberForces => member_forces_grid(ui, app, model, result),
            TableKind::SteelDesign => steel_design_grid(ui, app, lang, text),
            TableKind::ConcreteDesign => concrete_design_grid(ui, app, lang, text),
            _ => unreachable!("non-result kinds are handled below"),
        }
        return;
    }

    match kind {
        TableKind::Nodes => {
            // Snapshot the coordinates so the immutable model borrow ends before
            // `nodes_grid` needs `&mut app` to commit the edits.
            let coords: Vec<(NodeId, f64, f64, f64)> = model
                .nodes()
                .iter()
                .map(|n| (n.id, n.x, n.y, n.z))
                .collect();
            nodes_grid(ui, app, &coords);
        }
        TableKind::Elements => elements_grid(ui, model),
        TableKind::Supports => supports_grid(ui, model),
        TableKind::Loads => loads_grid(ui, model),
        TableKind::Connectors => connectors_grid(ui, app, model, lang, text),
        _ => unreachable!("result kinds are handled above"),
    }
}

/// Node coordinates (input) — **editable**.
///
/// Each coordinate is a [`egui::DragValue`] shown in the active length unit;
/// a drag or typed entry is committed only once the interaction ends (release
/// / focus loss), so one gesture is one undo step.  `coords` is the node
/// snapshot taken before drawing (the model borrow must be released first).
fn nodes_grid(ui: &mut egui::Ui, app: &mut ViewportApp, coords: &[(NodeId, f64, f64, f64)]) {
    let units = app.units;
    let lang = app.lang;
    ui.label(theme::small(t(lang, "table.edit_hint")).color(TextPalette::for_theme(app.dark_mode).help));
    // Edits detected this frame, applied after the grid so the model is never
    // mutated while it is being read for drawing.
    let mut pending: Vec<(NodeId, [f64; 3])> = Vec::new();
    egui::Grid::new("task_nodes")
        .striped(true)
        .num_columns(4)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            ui.strong(format!("X ({})", units.length_label()));
            ui.strong(format!("Y ({})", units.length_label()));
            ui.strong(format!("Z ({})", units.length_label()));
            ui.end_row();
            for &(id, x, y, z) in coords {
                ui.label(theme::mono(format!("N{}", id.0)));
                let mut next = [x, y, z];
                let mut edited = false;
                for axis in 0..3 {
                    let mut shown = units.len(next[axis]);
                    let response = ui.add(
                        egui::DragValue::new(&mut shown)
                            .speed(0.05)
                            .max_decimals(6),
                    );
                    let metres = units.metres(shown);
                    // Commit only when the interaction has ended, so a single
                    // drag / typed value produces a single undo step.
                    if (metres - next[axis]).abs() > 1e-12
                        && !response.dragged()
                        && !response.has_focus()
                    {
                        next[axis] = metres;
                        edited = true;
                    }
                }
                ui.end_row();
                if edited {
                    pending.push((id, next));
                }
            }
        });
    for (id, [x, y, z]) in pending {
        commit_node_edit(app, id, x, y, z);
    }
}

/// Apply a node-coordinate edit through the single undoable edit path.
///
/// Clones the current model, moves the node, and commits the transition, so
/// the change is undoable, reported as an engineering edit, and invalidates any
/// current analysis.  Returns `true` when the model actually changed; a no-op
/// edit (same coordinates) commits nothing.
fn commit_node_edit(app: &mut ViewportApp, id: NodeId, x: f64, y: f64, z: f64) -> bool {
    let Some(before) = app.project.model.as_ref() else {
        return false;
    };
    let Some(node) = before.nodes().iter().find(|n| n.id == id) else {
        return false;
    };
    if node.x == x && node.y == y && node.z == z {
        return false;
    }
    let mut next = before.clone();
    if next.update_node(id, x, y, z).is_err() {
        return false;
    }
    app.commit_edit(next, format!("Edit node N{}", id.0));
    true
}

/// Member connectivity (input).
fn elements_grid(ui: &mut egui::Ui, model: &EditModel) {
    egui::Grid::new("task_elements")
        .striped(true)
        .num_columns(3)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Member");
            ui.strong("Node i");
            ui.strong("Node j");
            ui.end_row();
            for member in model.members() {
                ui.label(theme::mono(format!("M{}", member.id.0)));
                ui.label(theme::mono(format!("N{}", member.node_i.0)));
                ui.label(theme::mono(format!("N{}", member.node_j.0)));
                ui.end_row();
            }
        });
}

/// Support conditions (input).
fn supports_grid(ui: &mut egui::Ui, model: &EditModel) {
    egui::Grid::new("task_supports")
        .striped(true)
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            ui.strong("Restraint");
            ui.end_row();
            for node in model.nodes() {
                if let Some(spec) = model.support(node.id) {
                    ui.label(theme::mono(format!("N{}", node.id.0)));
                    ui.label(spec.label());
                    ui.end_row();
                }
            }
        });
}

/// Nodal and member loads (input).
fn loads_grid(ui: &mut egui::Ui, model: &EditModel) {
    egui::Grid::new("task_loads")
        .striped(true)
        .num_columns(3)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Entity");
            ui.strong("Type");
            ui.strong("Values (SI)");
            ui.end_row();
            for node in model.nodes() {
                if let Some(spec) = model.nodal_load(node.id).filter(|s| !s.is_zero()) {
                    ui.label(theme::mono(format!("N{}", node.id.0)));
                    ui.label("Nodal");
                    ui.label(theme::mono(format!(
                        "F=({:.3e}, {:.3e}, {:.3e}) M=({:.3e}, {:.3e}, {:.3e})",
                        spec.fx, spec.fy, spec.fz, spec.mx, spec.my, spec.mz
                    )));
                    ui.end_row();
                }
            }
            for member in model.members() {
                if let Some(spec) = model
                    .member_uniform_load(member.id)
                    .filter(|s| !s.is_zero())
                {
                    ui.label(theme::mono(format!("M{}", member.id.0)));
                    ui.label("Uniform");
                    ui.label(theme::mono(format!(
                        "q=({:.3e}, {:.3e}, {:.3e})",
                        spec.qx, spec.qy, spec.qz
                    )));
                    ui.end_row();
                }
                for pl in model.member_point_loads_for(member.id) {
                    ui.label(theme::mono(format!("M{}", member.id.0)));
                    ui.label(format!("Point @ {:.3}", pl.xi));
                    ui.label(theme::mono(format!(
                        "({:.3e}, {:.3e}, {:.3e})",
                        pl.fx, pl.fy, pl.fz
                    )));
                    ui.end_row();
                }
            }
        });
}

/// Nodal displacements (result).
fn displacements_grid(
    ui: &mut egui::Ui,
    app: &ViewportApp,
    model: &EditModel,
    result: &FrameAnalysisResult3D,
) {
    let units = app.units;
    egui::Grid::new("task_displacements")
        .striped(true)
        .num_columns(7)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            for dof in Dof3D::ALL {
                ui.strong(dof_label(dof));
            }
            ui.end_row();
            for (i, node) in model.nodes().iter().enumerate() {
                ui.label(theme::mono(format!("N{}", node.id.0)));
                for dof in Dof3D::ALL {
                    let v = result.displacement(i, dof).unwrap_or(0.0);
                    // Translations in length units, rotations in radians.
                    let shown = if matches!(dof, Dof3D::Ux | Dof3D::Uy | Dof3D::Uz) {
                        units.len(v)
                    } else {
                        v
                    };
                    ui.label(theme::mono(fmt(shown)));
                }
                ui.end_row();
            }
        });
}

/// Support reactions (result).
fn reactions_grid(
    ui: &mut egui::Ui,
    app: &ViewportApp,
    model: &EditModel,
    result: &FrameAnalysisResult3D,
) {
    let units = app.units;
    egui::Grid::new("task_reactions")
        .striped(true)
        .num_columns(7)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            ui.strong("Node");
            for dof in Dof3D::ALL {
                ui.strong(dof_label(dof));
            }
            ui.end_row();
            for (i, node) in model.nodes().iter().enumerate() {
                // Only supported nodes can carry a reaction.
                if model.support(node.id).is_none() {
                    continue;
                }
                ui.label(theme::mono(format!("N{}", node.id.0)));
                for dof in Dof3D::ALL {
                    let v = result.reaction(i, dof).unwrap_or(0.0);
                    ui.label(theme::mono(fmt(units.force(v))));
                }
                ui.end_row();
            }
        });
}

/// Member end forces (result), globally oriented.
fn member_forces_grid(
    ui: &mut egui::Ui,
    app: &ViewportApp,
    model: &EditModel,
    result: &FrameAnalysisResult3D,
) {
    let units = app.units;
    egui::Grid::new("task_member_forces")
        .striped(true)
        .num_columns(8)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            for h in ["Member", "End", "Fx", "Fy", "Fz", "Mx", "My", "Mz"] {
                ui.strong(h);
            }
            ui.end_row();
            for (i, member) in model.members().iter().enumerate() {
                let Ok(f) = result.member_end_forces_global(i) else {
                    continue;
                };
                for (end, base) in [("i", 0usize), ("j", 6usize)] {
                    ui.label(theme::mono(format!("M{}", member.id.0)));
                    ui.label(end);
                    for k in 0..3 {
                        ui.label(theme::mono(fmt(units.force(f[base + k]))));
                    }
                    for k in 3..6 {
                        ui.label(theme::mono(fmt(units.force(f[base + k]))));
                    }
                    ui.end_row();
                }
            }
        });
}

/// Connectors (input): the elastic links and grounded springs, with the
/// recovered local forces when a current analysis result is available.
fn connectors_grid(
    ui: &mut egui::Ui,
    app: &ViewportApp,
    model: &EditModel,
    lang: Lang,
    text: TextPalette,
) {
    let springs = model.springs();
    let ground = model.ground_springs();
    if springs.is_empty() && ground.is_empty() {
        ui.label(theme::small(t(lang, "table.no_connectors")).color(text.help));
        return;
    }
    let result = app.analysis_result();
    if !springs.is_empty() {
        ui.label(theme::body("Elastic links").strong());
        egui::Grid::new("task_connectors_springs")
            .striped(true)
            .num_columns(7)
            .spacing([12.0, 3.0])
            .show(ui, |ui| {
                for h in ["Link", "Ni", "Nj", "axial (N/m)", "N", "Vy", "Vz"] {
                    ui.strong(h);
                }
                ui.end_row();
                for (i, s) in springs.iter().enumerate() {
                    ui.label(theme::mono(format!("L{}", s.id.0)));
                    ui.label(theme::mono(format!("N{}", s.node_i.0)));
                    ui.label(theme::mono(format!("N{}", s.node_j.0)));
                    ui.label(theme::mono(fmt(s.stiffness.axial)));
                    match result.and_then(|r| r.spring_forces.get(i)) {
                        Some(f) => {
                            ui.label(theme::mono(fmt(f[0])));
                            ui.label(theme::mono(fmt(f[1])));
                            ui.label(theme::mono(fmt(f[2])));
                        }
                        None => {
                            for _ in 0..3 {
                                ui.label("\u{2014}");
                            }
                        }
                    }
                    ui.end_row();
                }
            });
    }
    if !ground.is_empty() {
        if !springs.is_empty() {
            ui.separator();
        }
        ui.label(theme::body("Grounded springs").strong());
        egui::Grid::new("task_connectors_ground")
            .striped(true)
            .num_columns(4)
            .spacing([12.0, 3.0])
            .show(ui, |ui| {
                for h in ["Spring", "Node", "DOF", "Stiffness / Force"] {
                    ui.strong(h);
                }
                ui.end_row();
                let dofs = ["Ux", "Uy", "Uz", "Rx", "Ry", "Rz"];
                for (i, g) in ground.iter().enumerate() {
                    ui.label(theme::mono(format!("G{}", g.id.0)));
                    ui.label(theme::mono(format!("N{}", g.node.0)));
                    ui.label(theme::mono(dofs.get(g.dof).copied().unwrap_or("?")));
                    let force = result.and_then(|r| r.ground_spring_forces.get(i)).copied();
                    let shown = match force {
                        Some(f) => format!("{} / {}", fmt(g.stiffness), fmt(f)),
                        None => fmt(g.stiffness),
                    };
                    ui.label(theme::mono(shown));
                    ui.end_row();
                }
            });
    }
}

/// Steel member design checks (result): per-member demand/capacity ratios from
/// the active design settings, mirroring MIDAS Gen's design result table.
fn steel_design_grid(ui: &mut egui::Ui, app: &ViewportApp, lang: Lang, text: TextPalette) {
    match app.project.run_design() {
        DesignOutcome::Steel(report) => {
            ui.label(
                theme::small(format!(
                    "{} member(s) \u{b7} max DCR {:.3} \u{b7} {}",
                    report.checks.len(),
                    report.max_ratio(),
                    if report.passed() { "PASS" } else { "FAIL" },
                ))
                .color(if report.passed() { text.ok } else { text.error }),
            );
            ui.separator();
            egui::Grid::new("task_steel_design")
                .striped(true)
                .num_columns(6)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    for h in ["Member", "Axial", "M_y", "M_z", "Shear", "DCR"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for c in &report.checks {
                        ui.label(theme::mono(format!("M{}", c.member_idx)));
                        ui.label(theme::mono(fmt(c.axial_ratio)));
                        ui.label(theme::mono(fmt(c.moment_y_ratio)));
                        ui.label(theme::mono(fmt(c.moment_z_ratio)));
                        ui.label(theme::mono(fmt(c.shear_ratio)));
                        let (txt, color) = if c.passed {
                            ("PASS", text.ok)
                        } else {
                            ("FAIL", text.error)
                        };
                        ui.label(
                            theme::small(format!("{:.3} {txt}", c.governing_ratio)).color(color),
                        );
                        ui.end_row();
                    }
                });
        }
        DesignOutcome::Failed(msg) => {
            ui.label(theme::small(msg).color(text.stale));
        }
        // No design type, or a different type selected: guide the user.
        DesignOutcome::None | DesignOutcome::Concrete(_) => {
            ui.label(theme::small(t(lang, "table.design_none")).color(text.help));
        }
    }
}

/// Reinforced-concrete member design checks (result), mirroring MIDAS Gen's
/// concrete design result table.
fn concrete_design_grid(ui: &mut egui::Ui, app: &ViewportApp, lang: Lang, text: TextPalette) {
    match app.project.run_design() {
        DesignOutcome::Concrete(report) => {
            ui.label(
                theme::small(format!(
                    "{} member(s) \u{b7} max DCR {:.3} \u{b7} {}",
                    report.checks.len(),
                    report.max_ratio(),
                    if report.passed() { "PASS" } else { "FAIL" },
                ))
                .color(if report.passed() { text.ok } else { text.error }),
            );
            ui.separator();
            egui::Grid::new("task_concrete_design")
                .striped(true)
                .num_columns(6)
                .spacing([12.0, 3.0])
                .show(ui, |ui| {
                    for h in ["Member", "M", "V", "Flexure", "Shear", "DCR"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for c in &report.checks {
                        ui.label(theme::mono(format!("M{}", c.member_idx)));
                        ui.label(theme::mono(format!("{:.3e}", c.m)));
                        ui.label(theme::mono(format!("{:.3e}", c.v)));
                        ui.label(theme::mono(fmt(c.flexure_ratio)));
                        ui.label(theme::mono(fmt(c.shear_ratio)));
                        let (txt, color) = if c.passed {
                            ("PASS", text.ok)
                        } else {
                            ("FAIL", text.error)
                        };
                        ui.label(
                            theme::small(format!("{:.3} {txt}", c.governing_ratio)).color(color),
                        );
                        ui.end_row();
                    }
                });
        }
        DesignOutcome::Failed(msg) => {
            ui.label(theme::small(msg).color(text.stale));
        }
        // No design type, or a different type selected: guide the user.
        DesignOutcome::None | DesignOutcome::Steel(_) => {
            ui.label(theme::small(t(lang, "table.design_none")).color(text.help));
        }
    }
}

/// Short DOF label for a table header (`Ux`, `Ry`, …).
fn dof_label(dof: Dof3D) -> &'static str {
    match dof {
        Dof3D::Ux => "Ux",
        Dof3D::Uy => "Uy",
        Dof3D::Uz => "Uz",
        Dof3D::Rx => "Rx",
        Dof3D::Ry => "Ry",
        Dof3D::Rz => "Rz",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::{EditModel, SupportSpec};
    use viewport_poc::persistence;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    fn beam_app() -> ViewportApp {
        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app
    }

    fn frame(app: &mut ViewportApp, ctx: &egui::Context) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_table_window(app, ctx);
        });
    }

    /// Each table has a distinct, non-empty label in both languages.
    #[test]
    fn table_kinds_are_labelled() {
        for kind in TableKind::ALL {
            let en = kind.label(Lang::En);
            let zh = kind.label(Lang::Zh);
            assert!(!en.is_empty() && !zh.is_empty(), "{kind:?} label missing");
            assert_ne!(en, zh, "{kind:?} should be localised");
        }
    }

    /// Only the result tables are marked as needing a solved result.
    #[test]
    fn result_kinds_are_classified() {
        for kind in TableKind::ALL {
            let expected = matches!(
                kind,
                TableKind::Displacements
                    | TableKind::Reactions
                    | TableKind::MemberForces
                    | TableKind::SteelDesign
                    | TableKind::ConcreteDesign
            );
            assert_eq!(kind.is_result(), expected, "{kind:?}");
        }
    }

    /// Opening sets the window open and selects the requested table.
    #[test]
    fn open_selects_the_requested_table() {
        let ctx = egui::Context::default();
        open_table(&ctx, TableKind::Supports);
        let state = ctx
            .data(|d| d.get_temp::<TableState>(egui::Id::new(TABLE_ID)))
            .expect("state after open");
        assert!(state.open);
        assert_eq!(state.kind, TableKind::Supports);

        close_table(&ctx);
        let state = ctx
            .data(|d| d.get_temp::<TableState>(egui::Id::new(TABLE_ID)))
            .unwrap();
        assert!(!state.open);
        assert_eq!(state.kind, TableKind::Supports, "selection survives close");
    }

    /// Drawing every table headlessly (with and without a solved result) must
    /// not panic.
    #[test]
    fn every_table_draws_headlessly() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        for kind in TableKind::ALL {
            open_table(&ctx, kind);
            frame(&mut app, &ctx);
            // And with a loaded-then-cleared result path: no result yet.
            app = beam_app();
            frame(&mut app, &ctx);
        }
    }

    /// A committed node edit moves the node, is undoable, and a no-op edit
    /// commits nothing.
    #[test]
    fn editing_a_node_commits_through_the_undoable_path() {
        let mut app = beam_app();
        let id = app.project.model.as_ref().unwrap().nodes()[1].id;

        assert!(
            commit_node_edit(&mut app, id, 4.0, 1.5, 0.0),
            "a real move must commit"
        );
        let y = |app: &ViewportApp| {
            app.project
                .model
                .as_ref()
                .unwrap()
                .nodes()
                .iter()
                .find(|n| n.id == id)
                .unwrap()
                .y
        };
        assert_eq!(y(&app), 1.5);

        // Identical coordinates are a no-op (no extra history entry).
        assert!(!commit_node_edit(&mut app, id, 4.0, 1.5, 0.0));
        assert_eq!(y(&app), 1.5);

        // The edit is undoable.
        app.do_undo();
        assert_eq!(y(&app), 0.0, "undo must restore the original coordinate");
    }

    /// The steel design table renders a solved model with a steel check
    /// selected (per-member DCR rows), headlessly.
    #[test]
    fn steel_design_table_draws_with_result() {
        use viewport_poc::app_state::DesignType;
        use viewport_poc::edit_model::NodalLoadSpec;

        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1.0e4, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        app.project.load_model("beam".to_string(), m);
        app.project.set_design_type(DesignType::Steel);
        app.rebuild_scene();
        app.project.solve().unwrap();

        let ctx = egui::Context::default();
        open_table(&ctx, TableKind::SteelDesign);
        frame(&mut app, &ctx);
    }

    /// The concrete design table renders a solved model with a concrete check
    /// selected (per-member DCR rows), headlessly.
    #[test]
    fn concrete_design_table_draws_with_result() {
        use viewport_poc::app_state::DesignType;
        use viewport_poc::edit_model::NodalLoadSpec;

        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1.0e4, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        app.project.load_model("beam".to_string(), m);
        app.project.set_design_type(DesignType::Concrete);
        app.rebuild_scene();
        app.project.solve().unwrap();

        let ctx = egui::Context::default();
        open_table(&ctx, TableKind::ConcreteDesign);
        frame(&mut app, &ctx);
    }

    /// The connectors table renders both the input rows and the recovered
    /// spring forces when a current result is available, headlessly.
    #[test]
    fn connectors_table_draws_with_springs() {
        use structural_analysis::SpringStiffness;
        use viewport_poc::edit_model::NodalLoadSpec;

        let mut app = empty_app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        m.add_spring(a, b, SpringStiffness::axial(1.0e6), [0.0, 0.0, 1.0])
            .unwrap();
        m.add_ground_spring(b, 0, 5.0e5).unwrap();
        m.set_nodal_load(b, NodalLoadSpec::new(0.0, -1.0e4, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        app.project.load_model("beam".to_string(), m);
        app.rebuild_scene();
        app.project.solve().unwrap();

        let ctx = egui::Context::default();
        open_table(&ctx, TableKind::Connectors);
        frame(&mut app, &ctx);
    }
}
