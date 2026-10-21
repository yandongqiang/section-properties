//! Left-hand **Project** panel (Zed-like).
//!
//! The panel header is "Project"; under it sits the "Project file" path
//! section (open / save) and the **Model Explorer**, whose groups are
//! `Nodes`, `Members`, `Supports` and `Loads`.  Clicking a leaf selects the
//! corresponding entity through the authoritative
//! [`SelectionSet`](viewport_poc::selection::SelectionSet).
//!
//! The panel is collapsible; its width is preserved when reopened through the
//! shared layout-preset mechanism (Phase P7-3 / 159-B).

use egui;

use viewport_poc::i18n::t;

use viewport_poc::edit_model::EditModel;
use viewport_poc::selection::{SelectionSet, SelectionState};

use super::icons;
use super::layout;
use super::theme;
use crate::ViewportApp;

/// Smallest the left panel may be dragged.  Keeps the resize handle grabbable.
const TREE_MIN_WIDTH: f32 = 180.0;
/// Ceiling for the default left-panel width (points).
const TREE_DEFAULT_MAX: f32 = 340.0;
/// Floor for the default left-panel width (points).
const TREE_DEFAULT_MIN: f32 = 220.0;
/// Default left-panel width as a fraction of the window width.
const TREE_DEFAULT_FRACTION: f32 = 0.2;
/// The left panel may never exceed this fraction of the window width, so it can
/// never swallow the viewport.
const TREE_MAX_FRACTION: f32 = 0.45;

/// Draw the left Project panel.
pub fn show_model_tree(app: &mut ViewportApp, ctx: &egui::Context) {
    // A collapsed panel is not created at all, so the viewport reclaims its
    // space with no residual gap (matching the right / bottom panels).
    if app.left_panel_collapsed {
        return;
    }
    let window_w = ctx.screen_rect().width();
    let max_w = (window_w * TREE_MAX_FRACTION).max(TREE_DEFAULT_MAX);
    // Phase P7-3 C2: a persisted layout preset overrides the window-fraction
    // default width (egui still clamps it into the panel's allowed range).
    let default_w = layout::restored_tree_width(ctx).unwrap_or_else(|| {
        (window_w * TREE_DEFAULT_FRACTION).clamp(TREE_DEFAULT_MIN, TREE_DEFAULT_MAX)
    });

    egui::SidePanel::left("model_tree")
        .resizable(true)
        .min_width(TREE_MIN_WIDTH)
        .max_width(max_w)
        .default_width(default_w)
        .show(ctx, |ui| {
            // Compact panel header: leading glyph + label + trailing Hide.
            let lang = app.lang;
            theme::panel_header(ui, icons::panel_left, t(lang, "panel.project"), |ui| {
                if ui
                    .button(format!("\u{25c0} {}", t(lang, "panel.hide")))
                    .on_hover_text("Hide the Project panel")
                    .clicked()
                {
                    app.left_panel_collapsed = true;
                }
            });
            ui.separator();

            // File controls are drawn *above* the scrolling tree so they are
            // always visible: the tree's ScrollArea fills the remaining panel
            // height (egui `auto_shrink([false, false])`), which would otherwise
            // push this section below the fold and make it unreachable.
            project_file_section(app, ui);
            ui.separator();

            // MIDAS Gen NX operation model: a tabbed Tree Menu drives the
            // workflow (Menu / Tables / Group / Works).  The Works Tree tab
            // hosts the former Model Explorer.
            super::tree_menu::show_tree_menu(app, ui);

            // Publish the live panel width for layout-preset persistence
            // (Phase P7-3 C2).  `ui.max_rect()` is the panel's *inner* rect;
            // add the frame's inner margin back to recover the outer width.
            let margin = egui::Frame::side_top_panel(ui.style()).inner_margin;
            layout::publish_tree_width(ctx, ui.max_rect().width() + (margin.left + margin.right));
        });
}

/// The **Works Tree** body: the entity-selection explorer (Nodes / Members /
/// Supports / Loads).
///
/// This is the former Model Explorer, now reached through the Tree Menu's
/// *Works Tree* tab so the left panel matches MIDAS Gen NX's four-tab Tree
/// Menu.  Rows select through the authoritative
/// [`SelectionSet`](viewport_poc::selection::SelectionSet) with the
/// modifier-aware vocabulary (plain = replace, Shift = toggle, Ctrl/Cmd = add).
pub(crate) fn show_works_tree(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let lang = app.lang;
    ui.label(theme::header(t(lang, "panel.explorer")));

    let mut clicked: Option<SelectionState> = None;
    let mut clicked_shell: Option<viewport_poc::edit_model::ShellId> = None;
    let mut clicked_solid: Option<viewport_poc::edit_model::SolidId> = None;

    if let Some(model) = app.project.model.as_ref() {
        // Snapshot the rows under the model borrow, then render with
        // `&mut app` so the row context menus can run app commands.
        let rows = collect_tree(
            model,
            &app.selected,
            app.selected_shell(),
            app.selected_solid(),
            app.units,
        );
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                render_tree(
                    app,
                    ui,
                    &rows,
                    &mut clicked,
                    &mut clicked_shell,
                    &mut clicked_solid,
                );
            });
    } else {
        ui.label(t(app.lang, "status.no_model"));
    }

    // Phase P6: modifier-aware tree clicks, matching the viewport
    // (plain = replace, Shift = toggle, Ctrl/Cmd = add).
    if let Some(sel) = clicked {
        let mods = ui.ctx().input(|i| i.modifiers);
        if mods.shift {
            app.select_toggle(sel);
        } else if mods.command {
            app.select_add(sel);
        } else {
            app.select_only(sel);
        }
    }
    // A shell row selects the shell (it replaces the node/member selection —
    // the two are mutually exclusive, exactly like a viewport click).
    if let Some(shell) = clicked_shell {
        app.select_shell_only(shell);
    }
    if let Some(solid) = clicked_solid {
        app.select_solid_only(solid);
    }
}

/// One Model Explorer group.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TreeGroup {
    Nodes,
    Members,
    Shells,
    Solids,
    Supports,
    Loads,
}

impl TreeGroup {
    /// All groups in display order.
    const ALL: [TreeGroup; 6] = [
        TreeGroup::Nodes,
        TreeGroup::Members,
        TreeGroup::Shells,
        TreeGroup::Solids,
        TreeGroup::Supports,
        TreeGroup::Loads,
    ];

    fn label(self) -> &'static str {
        match self {
            TreeGroup::Nodes => "Nodes",
            TreeGroup::Members => "Members",
            TreeGroup::Shells => "Shells",
            TreeGroup::Solids => "Solids",
            TreeGroup::Supports => "Supports",
            TreeGroup::Loads => "Loads",
        }
    }
}

/// One row of the Model Explorer, snapshotted from the model.
#[derive(Debug, Clone)]
struct TreeRow {
    text: String,
    selected: bool,
    target: SelectionState,
    /// Set for shell rows: shells are selected through the scene's
    /// view-only shell selection, not through [`SelectionState`].
    shell: Option<viewport_poc::edit_model::ShellId>,
    /// Set for solid rows: selected through the scene's view-only solid
    /// selection, like shells.
    solid: Option<viewport_poc::edit_model::SolidId>,
}

/// Snapshot every Model Explorer group into rows.
///
/// The row labels are built under the (immutable) model borrow; rendering
/// then happens with `&mut ViewportApp` so the right-click menus can call
/// app commands directly.
fn collect_tree(
    model: &EditModel,
    selection: &SelectionSet,
    selected_shell: Option<viewport_poc::edit_model::ShellId>,
    selected_solid: Option<viewport_poc::edit_model::SolidId>,
    app_units: viewport_poc::units::UnitSystem,
) -> Vec<(TreeGroup, Vec<TreeRow>)> {
    let mut out: Vec<(TreeGroup, Vec<TreeRow>)> = Vec::with_capacity(TreeGroup::ALL.len());

    let mut nodes = Vec::new();
    for node in model.nodes() {
        let is_sel = selection.contains_node(node.id);
        let sup_label = match model.support(node.id) {
            Some(spec) => format!(" [{}]", spec.label()),
            None => String::new(),
        };
        let load_label = match model.nodal_load(node.id) {
            Some(spec) if !spec.is_zero() => " [L]".to_string(),
            _ => String::new(),
        };
        // Coordinates are shown in the active display units.
        let units = app_units;
        nodes.push(TreeRow {
            text: format!(
                "N{} ({:.1}, {:.1}, {:.1}){}{}",
                node.id.0,
                units.len(node.x),
                units.len(node.y),
                units.len(node.z),
                sup_label,
                load_label
            ),
            selected: is_sel,
            target: SelectionState::Node(node.id),
            shell: None,
            solid: None,
        });
    }
    out.push((TreeGroup::Nodes, nodes));

    let mut members = Vec::new();
    for member in model.members() {
        let is_sel = selection.contains_member(member.id);
        let load_label = match model.member_uniform_load(member.id) {
            Some(spec) if !spec.is_zero() => " [L]".to_string(),
            _ => String::new(),
        };
        let point_label = if model.has_member_point_loads(member.id) {
            " [P]".to_string()
        } else {
            String::new()
        };
        // Pin marker for rotational end releases (MIDAS-style).
        let release_label = match EditModel::release_label(member.releases) {
            Some("Pin i") => " [\u{25cb}i]".to_string(),
            Some("Pin j") => " [\u{25cb}j]".to_string(),
            Some(_) => " [\u{25cb}i+j]".to_string(),
            None => String::new(),
        };
        members.push(TreeRow {
            text: format!(
                "M{}: N{} \u{2192} N{}{}{}{}",
                member.id.0,
                member.node_i.0,
                member.node_j.0,
                load_label,
                point_label,
                release_label
            ),
            selected: is_sel,
            target: SelectionState::Member(member.id),
            shell: None,
            solid: None,
        });
    }
    out.push((TreeGroup::Members, members));

    // Shells: flat four-node plates.  They are selected through the scene's
    // shell selection (not `SelectionState`), so their rows carry a shell id.
    let mut shells = Vec::new();
    for shell in model.shells() {
        let pressure_label = match model.shell_pressure(shell.id) {
            Some(p) if p != 0.0 => format!(" [p={p:+.3e}]"),
            _ => String::new(),
        };
        let material_label = match shell.material_id {
            Some(_) => String::new(),
            None => " [\u{26a0}no material]".to_string(),
        };
        shells.push(TreeRow {
            text: format!(
                "SH{}: N{} \u{2192} N{} \u{2192} N{} \u{2192} N{}{}{}",
                shell.id.0,
                shell.nodes[0].0,
                shell.nodes[1].0,
                shell.nodes[2].0,
                shell.nodes[3].0,
                material_label,
                pressure_label
            ),
            selected: selected_shell == Some(shell.id),
            target: SelectionState::None,
            shell: Some(shell.id),
            solid: None,
        });
    }
    out.push((TreeGroup::Shells, shells));

    // Solids: Tet4 and Hex8 continuum elements, selected through the scene's
    // solid selection (not `SelectionState`), like shells.
    let mut solids = Vec::new();
    for solid in model.solid_tet4s() {
        let material_label = match solid.material_id {
            Some(_) => String::new(),
            None => " [\u{26a0}no material]".to_string(),
        };
        let load_label = match model.solid_load(solid.id) {
            Some((_, magnitude)) if magnitude != 0.0 => format!(" [F={magnitude:+.3e} N]"),
            _ => String::new(),
        };
        solids.push(TreeRow {
            text: format!(
                "So{}: Tet4 {} {} {} {}{}{}",
                solid.id.0,
                solid.nodes[0].0,
                solid.nodes[1].0,
                solid.nodes[2].0,
                solid.nodes[3].0,
                material_label,
                load_label
            ),
            selected: selected_solid == Some(solid.id),
            target: SelectionState::None,
            shell: None,
            solid: Some(solid.id),
        });
    }
    for solid in model.solid_hex8s() {
        let material_label = match solid.material_id {
            Some(_) => String::new(),
            None => " [\u{26a0}no material]".to_string(),
        };
        let load_label = match model.solid_load(solid.id) {
            Some((_, magnitude)) if magnitude != 0.0 => format!(" [F={magnitude:+.3e} N]"),
            _ => String::new(),
        };
        solids.push(TreeRow {
            text: format!(
                "So{}: Hex8 {} {} {} {} {} {} {} {}{}{}",
                solid.id.0,
                solid.nodes[0].0,
                solid.nodes[1].0,
                solid.nodes[2].0,
                solid.nodes[3].0,
                solid.nodes[4].0,
                solid.nodes[5].0,
                solid.nodes[6].0,
                solid.nodes[7].0,
                material_label,
                load_label
            ),
            selected: selected_solid == Some(solid.id),
            target: SelectionState::None,
            shell: None,
            solid: Some(solid.id),
        });
    }
    out.push((TreeGroup::Solids, solids));

    let mut supports = Vec::new();
    for node in model.nodes() {
        if let Some(spec) = model.support(node.id) {
            supports.push(TreeRow {
                text: format!("N{}: {}", node.id.0, spec.label()),
                selected: selection.contains_node(node.id),
                target: SelectionState::Node(node.id),
                shell: None,
                solid: None,
            });
        }
    }
    out.push((TreeGroup::Supports, supports));

    let mut loads = Vec::new();
    for node in model.nodes() {
        if let Some(spec) = model.nodal_load(node.id).filter(|s| !s.is_zero()) {
            loads.push(TreeRow {
                text: format!(
                    "N{}: F=({:.3e}, {:.3e}, {:.3e}) M=({:.3e}, {:.3e}, {:.3e})",
                    node.id.0, spec.fx, spec.fy, spec.fz, spec.mx, spec.my, spec.mz
                ),
                selected: selection.contains_node(node.id),
                target: SelectionState::Node(node.id),
                shell: None,
                solid: None,
            });
        }
    }
    for member in model.members() {
        if let Some(spec) = model
            .member_uniform_load(member.id)
            .filter(|s| !s.is_zero())
        {
            loads.push(TreeRow {
                text: format!(
                    "M{}: q=({:.3e}, {:.3e}, {:.3e})",
                    member.id.0, spec.qx, spec.qy, spec.qz
                ),
                selected: selection.contains_member(member.id),
                target: SelectionState::Member(member.id),
                shell: None,
                solid: None,
            });
        }
        for pl in model.member_point_loads_for(member.id) {
            loads.push(TreeRow {
                text: format!(
                    "M{}: P @ {:.2} = ({:.3e}, {:.3e}, {:.3e})",
                    member.id.0, pl.xi, pl.fx, pl.fy, pl.fz
                ),
                selected: selection.contains_member(member.id),
                target: SelectionState::Member(member.id),
                shell: None,
                solid: None,
            });
        }
    }
    out.push((TreeGroup::Loads, loads));

    out
}

/// Render the Model Explorer groups, returning any newly requested selection
/// (from a plain click; modifiers are resolved by the caller).
///
/// Every row and every group header carries a right-click menu — the CAD
/// tree's select / activate / delete vocabulary — implemented by
/// [`entity_context_menu`], [`shell_context_menu`] and [`group_context_menu`].
fn render_tree(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    rows: &[(TreeGroup, Vec<TreeRow>)],
    clicked: &mut Option<SelectionState>,
    clicked_shell: &mut Option<viewport_poc::edit_model::ShellId>,
    clicked_solid: &mut Option<viewport_poc::edit_model::SolidId>,
) {
    for (group, group_rows) in rows {
        let group = *group;
        let header =
            egui::CollapsingHeader::new(format!("{} ({})", group.label(), group_rows.len()))
                .default_open(matches!(
                    group,
                    TreeGroup::Nodes | TreeGroup::Members | TreeGroup::Shells | TreeGroup::Solids
                ))
                .show(ui, |ui| {
                    for row in group_rows {
                        if let Some(shell) = row.shell {
                            // Shell rows select through the scene's shell
                            // selection (one shell at a time).
                            let response = ui.selectable_label(row.selected, &row.text);
                            if response.clicked() {
                                *clicked_shell = Some(shell);
                            }
                            response.context_menu(|ui| {
                                shell_context_menu(app, ui, shell);
                            });
                        } else if let Some(solid) = row.solid {
                            // Solid rows select through the scene's solid
                            // selection (one solid at a time).
                            let response = ui.selectable_label(row.selected, &row.text);
                            if response.clicked() {
                                *clicked_solid = Some(solid);
                            }
                            response.context_menu(|ui| {
                                solid_context_menu(app, ui, solid);
                            });
                        } else {
                            let response = ui.selectable_label(row.selected, &row.text);
                            if response.clicked() {
                                *clicked = Some(row.target);
                            }
                            let target = row.target;
                            response.context_menu(|ui| {
                                entity_context_menu(app, ui, target);
                            });
                        }
                    }
                });
        header
            .header_response
            .context_menu(|ui| group_context_menu(app, ui, group));
    }
}

/// Right-click menu for a shell row: the select / delete vocabulary.  Shells
/// have no view-only hide state (only nodes and members do), so the
/// activate family is absent rather than fake.
fn shell_context_menu(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    shell: viewport_poc::edit_model::ShellId,
) {
    ui.label(theme::header(format!("Shell SH{}", shell.0)));
    if ui.button("Select").clicked() {
        app.select_shell_only(shell);
        ui.close_menu();
    }
    if ui.button("Unselect").clicked() {
        if app.selected_shell() == Some(shell) {
            app.clear_shell_selection();
        }
        ui.close_menu();
    }
    ui.separator();
    if ui.button("Delete").clicked() {
        // One undo step; the model's cascade removes the shell's pressures.
        app.delete_shell(shell);
        ui.close_menu();
    }
}

/// Right-click menu for a solid row: the select / delete vocabulary.
fn solid_context_menu(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    solid: viewport_poc::edit_model::SolidId,
) {
    ui.label(theme::header(format!("Solid So{}", solid.0)));
    if ui.button("Select").clicked() {
        app.select_solid_only(solid);
        ui.close_menu();
    }
    if ui.button("Unselect").clicked() {
        if app.selected_solid() == Some(solid) {
            app.clear_solid_selection();
        }
        ui.close_menu();
    }
    ui.separator();
    if ui.button("Delete").clicked() {
        // One undo step; the model's cascade removes the solid's body loads.
        app.delete_solid(solid);
        ui.close_menu();
    }
}

/// Right-click menu for one entity row: the select / activate / delete
/// vocabulary of a CAD model tree.
///
/// `Select` replaces the selection, `Select +` adds to it, `Unselect` drops
/// just this entity, `Unselect all` clears everything.  `Activate` shows the
/// entity again, `Activate +` also brings back everything attached to it
/// (a node's members, a member's end nodes), `Deactivate` hides it and
/// `Activate all` shows the whole model.  `Delete` removes the entity (or the
/// whole selection when the target is part of it) as one undoable step.
fn entity_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, target: SelectionState) {
    if ui.button("Select").clicked() {
        app.select_only(target);
        ui.close_menu();
    }
    if ui.button("Select +").clicked() {
        app.select_add(target);
        ui.close_menu();
    }
    if ui.button("Unselect").clicked() {
        app.select_remove(target);
        ui.close_menu();
    }
    if ui.button("Unselect all").clicked() {
        app.clear_selection();
        ui.close_menu();
    }
    ui.separator();
    if ui.button("Activate").clicked() {
        app.activate_target(target);
        ui.close_menu();
    }
    if ui.button("Activate +").clicked() {
        app.activate_related(target);
        ui.close_menu();
    }
    if ui.button("Deactivate").clicked() {
        app.hide_target_or_selection(target);
        ui.close_menu();
    }
    if ui.button("Activate all").clicked() {
        app.show_all_hidden();
        ui.close_menu();
    }
    ui.separator();
    if ui.button("Delete").clicked() {
        app.delete_target_or_selection(target);
        ui.close_menu();
    }
}

/// Right-click menu for a group header: the group-wide actions of the same
/// vocabulary (`Activate all` / `Unselect all`).
fn group_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, group: TreeGroup) {
    ui.label(theme::header(group.label()));
    if ui.button("Activate all").clicked() {
        app.show_all_hidden();
        ui.close_menu();
    }
    if ui.button("Unselect all").clicked() {
        app.clear_selection();
        ui.close_menu();
    }
    if matches!(
        group,
        TreeGroup::Nodes
            | TreeGroup::Members
            | TreeGroup::Shells
            | TreeGroup::Solids
            | TreeGroup::Supports
            | TreeGroup::Loads
    ) {
        ui.separator();
        ui.label(theme::small("Right-click a row for its own menu."));
    }
}

/// File path / open / save controls, pinned to the top of the browser so they
/// are always visible.
///
/// A dead-ended **Open** / **Save** (no usable path) raises
/// [`ViewportApp::focus_project_path`]; the section is then forced open and its
/// field focused, so the command guides the user to type a path instead of
/// erroring.  The flag is only cleared once the field has actually been drawn
/// and focused — the header's open *animation* can delay the body by a frame —
/// and a request raised by a button inside this section survives to the next
/// frame.
fn project_file_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let text = super::theme::TextPalette::for_theme(app.dark_mode);
    let reveal = app.focus_project_path;
    egui::CollapsingHeader::new("Project file")
        .default_open(false)
        .open(reveal.then_some(true))
        .show(ui, |ui| {
            ui.label("File path:");
            let response = ui.add(
                egui::TextEdit::singleline(&mut app.file_path_input)
                    .hint_text("path to a .saproject file"),
            );
            if app.focus_project_path {
                response.request_focus();
                // Consumed only now that the field is really on screen.
                app.focus_project_path = false;
            }
            ui.horizontal(|ui| {
                if ui.button("Open").clicked() {
                    app.request_open();
                }
                if ui.button("Save").clicked() {
                    app.do_save();
                }
                if ui.button("Save As").clicked() {
                    app.do_save_as();
                }
            });
            if app.is_dirty() {
                ui.label(egui::RichText::new("\u{26a0} Unsaved changes").color(text.stale));
            } else if app.project_path.is_some() {
                ui.label(egui::RichText::new("\u{2713} Saved").color(text.ok));
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    /// Run one headless frame of the left panel.
    fn frame(app: &mut ViewportApp, ctx: &egui::Context) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 700.0),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            show_model_tree(app, ctx);
        });
    }

    #[test]
    fn reveal_expands_and_focuses_the_project_file_field() {
        let mut app = app();
        app.focus_project_path = true;
        let ctx = egui::Context::default();
        // The section animates open, so the field only appears a few frames
        // after the request; the flag is cleared exactly when it is focused.
        for _ in 0..30 {
            frame(&mut app, &ctx);
            if !app.focus_project_path {
                break;
            }
        }
        assert!(
            !app.focus_project_path,
            "the reveal request must be consumed once the field is drawn"
        );
        assert!(
            ctx.memory(|m| m.focused().is_some()),
            "the revealed path field must take keyboard focus"
        );
    }

    /// A model tree app: one 4 m beam with a fixed support at node A.
    fn tree_app() -> (
        ViewportApp,
        viewport_poc::edit_model::NodeId,
        viewport_poc::edit_model::MemberId,
    ) {
        use viewport_poc::edit_model::{EditModel, SupportSpec};
        let mut app = app();
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        (app, a, mem)
    }

    /// The row groups are snapshotted in order, with the pin / support / load
    /// markers the tree is expected to show.
    #[test]
    fn collect_tree_snapshots_every_group() {
        use viewport_poc::selection::{SelectionSet, SelectionState};
        let (app, a, mem) = tree_app();
        let model = app.project.model.as_ref().unwrap();
        let rows = collect_tree(model, &SelectionSet::default(), None, None, app.units);
        assert_eq!(rows.len(), 6);
        assert_eq!(rows[0].0, TreeGroup::Nodes);
        assert_eq!(rows[0].1.len(), 2);
        assert_eq!(rows[1].0, TreeGroup::Members);
        assert_eq!(rows[1].1.len(), 1);
        assert_eq!(rows[2].0, TreeGroup::Shells);
        assert!(rows[2].1.is_empty(), "no shells in this model");
        assert_eq!(rows[3].0, TreeGroup::Solids);
        assert!(rows[3].1.is_empty(), "no solids in this model");
        assert_eq!(rows[4].0, TreeGroup::Supports);
        assert_eq!(rows[4].1.len(), 1, "the fixed node shows under Supports");
        assert_eq!(rows[5].0, TreeGroup::Loads);
        assert!(rows[5].1.is_empty(), "no loads in this model");

        // Member rows carry the connectivity text.
        assert_eq!(rows[1].1[0].target, SelectionState::Member(mem));
        assert!(rows[1].1[0].text.contains("N0"));
        assert_eq!(rows[0].1[0].target, SelectionState::Node(a));
    }

    /// The tree's context-menu vocabulary, driven through the app methods the
    /// menu calls: select / select+ / unselect / unselect-all and the
    /// activate / deactivate family.
    #[test]
    fn context_menu_actions_select_and_activate() {
        use viewport_poc::edit_model::MemberId;
        use viewport_poc::selection::SelectionState;
        let (mut app, a, mem) = tree_app();
        let node = SelectionState::Node(a);
        let member = SelectionState::Member(mem);

        // Select replaces, Select + adds.
        app.select_only(node);
        assert_eq!(app.selected.len(), 1);
        app.select_add(member);
        assert_eq!(app.selected.len(), 2);
        // Unselect drops just that entity.
        app.select_remove(member);
        assert!(!app.selected.contains_member(MemberId(0)));
        assert_eq!(app.selected.len(), 1);
        // Unselect all clears everything.
        app.clear_selection();
        assert!(app.selected.is_empty());

        // Deactivate hides (view-only); the model is untouched.
        let fingerprint = app.project.model.as_ref().unwrap().fingerprint();
        app.hide_target_or_selection(member);
        assert!(app.display.is_member_hidden(mem));
        app.hide_target_or_selection(node);
        assert!(app.display.is_node_hidden(a));

        // Activate brings one entity back, Activate + also its neighbours.
        app.activate_target(node);
        assert!(!app.display.is_node_hidden(a));
        assert!(app.display.is_member_hidden(mem));
        app.activate_related(node);
        assert!(
            !app.display.is_member_hidden(mem),
            "activating a node must bring its members back"
        );

        // Activate all shows everything.
        app.hide_selected();
        app.show_all_hidden();
        assert!(!app.display.is_node_hidden(a));
        assert!(!app.display.is_member_hidden(mem));

        // Nothing above touched the engineering data.
        assert_eq!(
            app.project.model.as_ref().unwrap().fingerprint(),
            fingerprint
        );
    }

    /// Drawing the tree headlessly with a selection must not panic.
    #[test]
    fn tree_draws_with_selection() {
        use viewport_poc::selection::SelectionState;
        let (mut app, a, _) = tree_app();
        app.select_only(SelectionState::Node(a));
        let ctx = egui::Context::default();
        frame(&mut app, &ctx);
        assert_eq!(app.selected.primary(), SelectionState::Node(a));
    }
}
