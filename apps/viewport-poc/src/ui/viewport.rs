//! Central 3D viewport canvas: geometry, loads, supports, and result
//! overlays.
//!
//! This is a straight move of the former `update()` central-panel body —
//! the drawing order and colors are unchanged.

use eframe::egui_glow;
use egui;
use structural_analysis::{ContourField, Dof3D};

use viewport_poc::app_state::{self, AppMessage};
use viewport_poc::camera::{Camera3D, ScreenPos, StandardView};
use viewport_poc::display::{
    ContourQuantity, ResultViewMode, contour_band_color, contour_values, fmt_eng, magnitude_color,
    max_abs, normalize,
};
use viewport_poc::edit_model::{EditModel, MemberPointLoad3D, NodeId, SupportSpec};
use viewport_poc::project;
use viewport_poc::scene::ViewportScene;
use viewport_poc::selection::{ScreenRect, SelectionState};

use super::gl_renderer::{self, RenderMode};
use super::module::WorkModule;
use super::theme::{TextPalette, ViewportPalette};
use crate::{
    AnimationMode, BoundaryPopup, MeasureAnnotation, MeasureKind, MeasureMode, SnapKind,
    SnapSettings, SnapTarget, ViewportApp,
};

/// Samples per member for the deformed-shape curve.
const DEFORM_SAMPLES: usize = 12;

/// Side length of the view-cube gizmo (points).
const VIEW_CUBE_SIZE: f32 = 90.0;
/// Margin between the view cube and the viewport corner (points).
const VIEW_CUBE_MARGIN: f32 = 12.0;
/// Screen-space threshold for snap detection (P33).
const SNAP_THRESHOLD_PX: f64 = 15.0;
/// Grid spacing for snap-to-grid (P33), matching the ground grid.
const SNAP_GRID_STEP: f64 = 1.0;
/// Click radius (points) around a projected cube corner that snaps to `Iso`.
const CUBE_CORNER_SNAP_PX: f32 = 7.0;
/// Click band (points) around a visible cube edge that snaps to the edge's
/// 45° two-axis view (Phase P7-2).
const CUBE_EDGE_SNAP_PX: f32 = 8.0;

/// On-screen mouse-binding reminder drawn over the viewport.
///
/// Kept as a constant (not built from the input handler) so the help text and
/// the actual bindings — the pure [`drag_action`] table — are edited together.
const HELP_BINDINGS: &str = "L-click: select | L-drag: box select | Shift/Ctrl-click: add | \
M-drag: pan | Shift+M-drag: orbit | R-drag: pan | Wheel: zoom | Alt+L-drag: cut | \
R: reset | F: fit | 1-4: views | Ctrl+A: all | Del: delete | Dbl-click: edit | \
R-click: menu | Esc: clear";

/// Shorter reminder shown before any model is loaded.
const HELP_BINDINGS_EMPTY: &str = "L-click: select | L-drag: box select | M-drag: pan | \
Shift+M-drag: orbit | R-drag: pan | Wheel: zoom | R: reset | F: fit | 1-4: views | \
Dbl-click: edit | R-click: menu | Esc: clear";

/// A camera / selection gesture, resolved purely from a pointer button and the
/// active modifier keys (the viewport's binding table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DragAction {
    /// Rubber-band box select — a plain left drag.
    BoxSelect,
    /// Orbit (rotate) the camera — Shift + middle drag.
    Orbit,
    /// Pan the camera target in the camera plane — middle or right drag.
    Pan,
    /// Slide the section-cut plane — Alt + left drag.
    SectionCut,
}

/// Resolve `(button, modifiers)` to the drag gesture it performs, or `None`
/// for a combination with no binding.
///
/// Pure and total so the binding table is unit-testable in isolation from
/// egui.  The click threshold ("a drag only counts once the pointer has moved
/// a bit") is applied by egui itself (`max_click_dist`) before it reports a
/// drag, so it is not part of this decision.
fn drag_action(button: egui::PointerButton, mods: egui::Modifiers) -> Option<DragAction> {
    use egui::PointerButton as B;
    match button {
        // Left = select (drag = box select); Alt promotes the drag to the
        // section-cut slide.
        B::Primary => Some(if mods.alt {
            DragAction::SectionCut
        } else {
            DragAction::BoxSelect
        }),
        // Middle = pan; Shift promotes it to orbit.
        B::Middle => Some(if mods.shift {
            DragAction::Orbit
        } else {
            DragAction::Pan
        }),
        // Right = pan (unchanged).
        B::Secondary => Some(DragAction::Pan),
        _ => None,
    }
}

/// How a bare (non-drag) click updates the selection, from the modifier keys.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ClickSelect {
    /// Plain click replaces the selection.
    Replace,
    /// Shift+click toggles the clicked entity in the selection.
    Toggle,
    /// Ctrl/Cmd+click adds the clicked entity to the selection.
    Add,
}

/// Resolve the click-selection behaviour from the modifier keys (pure).
fn click_select(mods: egui::Modifiers) -> ClickSelect {
    if mods.shift {
        ClickSelect::Toggle
    } else if mods.command {
        ClickSelect::Add
    } else {
        ClickSelect::Replace
    }
}

/// Draw the 3-D viewport into `ui` (the centre workspace's content region).
///
/// Phase 159-B2/C: this used to create its own **root** `CentralPanel`.  It now
/// draws into the caller's `Ui` so `ui::workspace::show_center_workspace` can
/// scope the viewport, the workspace tab bar and the output dock to the centre
/// region.  This is the only change to this file; the drawing order and colours
/// are otherwise unchanged.
pub fn show_viewport(app: &mut ViewportApp, ui: &mut egui::Ui) {
    if app.four_view && gl_renderer::mode() == RenderMode::Gpu {
        show_four_view(app, ui);
        return;
    }
    show_single_viewport(app, ui);
}

/// Standard-view label and preset for quadrant `i` (0=TL, 1=TR, 2=BL, 3=BR).
fn quadrant_preset(i: usize) -> (&'static str, StandardView) {
    match i {
        0 => ("Iso", StandardView::Iso),
        1 => ("Front", StandardView::Front),
        2 => ("Top", StandardView::Top),
        _ => ("Right", StandardView::Right),
    }
}

/// Render an inactive quadrant: GPU-only 3-D model + border + label.
fn render_inactive_quadrant(
    app: &ViewportApp,
    ui: &mut egui::Ui,
    rect: egui::Rect,
    cam: &Camera3D,
    label: &str,
    pal: ViewportPalette,
) {
    let painter = ui.painter_at(rect);
    let w = rect.width() as f64;
    let h = rect.height() as f64;
    if w < 10.0 || h < 10.0 {
        return;
    }
    painter.rect_filled(rect, 0.0, pal.bg);

    let ctx = ui.ctx().clone();
    let scene = match &app.scene {
        Some(s) => s,
        None => return,
    };

    let th_override: Option<Vec<f64>> =
        if app.animation.mode == AnimationMode::TimeHistory {
            app.displacement_field()
        } else {
            None
        };

    let active_stress_field: Option<&[f64]> = if app.display.contour_quantity
        == ContourQuantity::VonMises
    {
        app.project.shell_von_mises()
    } else {
        app.cached_stress_field
            .as_ref()
            .filter(|(q, _)| *q == app.display.contour_quantity)
            .map(|(_, f)| f.as_slice())
    };

    let show_base = app.display.show_undeformed
        && matches!(
            app.display.mode,
            ResultViewMode::Deformed | ResultViewMode::Contour | ResultViewMode::Displacement
        );

    let geom = gl_renderer::GlGeometry::build(
        cam,
        scene,
        &app.display,
        &app.selected,
        app.analysis_result(),
        th_override.as_deref(),
        active_stress_field,
        show_base,
        w / h,
        ctx.pixels_per_point(),
        pal,
    );
    let callback = egui_glow::CallbackFn::new(move |info, painter| {
        gl_renderer::paint(painter, &info, &geom);
    });
    painter.add(egui::PaintCallback {
        rect,
        callback: std::sync::Arc::new(callback),
    });

    let border = egui::Stroke::new(2.0, pal.selected);
    painter.rect_stroke(rect, 0.0, border);
    painter.text(
        rect.min + egui::vec2(6.0, 4.0),
        egui::Align2::LEFT_TOP,
        label,
        egui::FontId::proportional(13.0),
        pal.label,
    );
}

/// Four-view layout: 2×2 grid of viewports.  The active quadrant gets full
/// interactions; the other three are GPU-only snapshots.
fn show_four_view(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let pal = ViewportPalette::for_theme(app.dark_mode);
    let avail = ui.available_size();
    let half = egui::vec2(avail.x * 0.5, avail.y * 0.5);

    let active = app.active_viewport;

    // Sync active camera into the 4-camera array.
    app.viewport_cameras[active] = app.camera.clone();
    let viewport_cams = app.viewport_cameras.clone();

    let origin = ui.cursor().min;
    let rects = [
        egui::Rect::from_min_size(origin, half),
        egui::Rect::from_min_size(origin + egui::vec2(half.x, 0.0), half),
        egui::Rect::from_min_size(origin + egui::vec2(0.0, half.y), half),
        egui::Rect::from_min_size(origin + half, half),
    ];

    for i in 0..4u8 {
        if i as usize == active {
            continue;
        }
        let (label, _) = quadrant_preset(i as usize);
        render_inactive_quadrant(app, ui, rects[i as usize], &viewport_cams[i as usize], label, pal);
    }

    let ctx = ui.ctx().clone();
    let pointer = ctx.input(|i| i.pointer.interact_pos());
    if let Some(pos) = pointer {
        for i in 0..4u8 {
            if i as usize == active {
                continue;
            }
            if rects[i as usize].contains(pos)
                && ctx.input(|i| i.pointer.primary_clicked())
            {
                app.active_viewport = i as usize;
                app.camera = app.viewport_cameras[i as usize].clone();
                return;
            }
        }
    }

    let active_rect = rects[active];
    #[allow(deprecated)]
    ui.allocate_ui_at_rect(active_rect, |sub_ui| {
        show_single_viewport(app, sub_ui);
    });
}

fn show_single_viewport(app: &mut ViewportApp, ui: &mut egui::Ui) {
    // Surface any one-shot GPU-renderer message (e.g. a runtime fallback).
    if let Some(msg) = gl_renderer::take_message() {
        app.messages.push(AppMessage::warning(msg));
    }

    // Theme-dependent viewport palette (Phase P7-2): the 3-D canvas follows
    // the light/dark toggle, re-read every frame so a theme switch is
    // immediate in both renderers.
    let pal = ViewportPalette::for_theme(app.dark_mode);

    // Owned clone of the context so the rest of this function can keep using
    // `ctx` (the body below was written against a `&egui::Context`).
    let ctx = ui.ctx().clone();

    {
        app.validate_selection();

        let (rect, response) =
            ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        let w = rect.width() as f64;
        let h = rect.height() as f64;
        if w < 10.0 || h < 10.0 {
            return;
        }

        painter.rect_filled(rect, 0.0, pal.bg);

        // The view cube lives in the bottom-right corner; its rect is fixed for
        // the whole frame, so viewport clicks inside it are not treated as
        // selections.
        let gizmo_rect = view_cube_rect(rect);

        // Camera / selection / section-cut gestures — none of these trigger a
        // solve.  The binding table is the pure [`drag_action`] function, so
        // the rules live in exactly one place and are unit-tested:
        //
        //   left drag              → box select   (Alt+left = section cut)
        //   middle drag            → pan          (Shift+middle = orbit)
        //   right drag             → pan
        //   wheel                  → zoom
        //
        // A press that stays under egui's small click threshold is a **click**
        // (handled further down as a plain selection), not a drag: egui only
        // reports `dragged_by` / `drag_started_by` once the pointer has moved
        // past `max_click_dist`, so no explicit threshold check is needed here.
        //
        // A drag that starts on the view cube belongs to the gizmo (which
        // orbits itself), never to the viewport camera / box select.
        let mods = ctx.input(|i| i.modifiers);
        let primary_action = drag_action(egui::PointerButton::Primary, mods);

        if response.drag_started_by(egui::PointerButton::Primary) {
            let over_gizmo = response
                .interact_pointer_pos()
                .is_some_and(|p| gizmo_rect.contains(p));
            // If the press landed on a node and no modifiers are held,
            // enter drag-to-move mode instead of box select.
            let mut start_drag_move = None;
            if primary_action == Some(DragAction::BoxSelect)
                && !over_gizmo
                && !mods.shift
                && !mods.command
                && let Some(pos) = response.interact_pointer_pos()
            {
                let local = [
                    pos.x as f64 - rect.min.x as f64,
                    pos.y as f64 - rect.min.y as f64,
                ];
                let hit = app.pick(local, [w, h]);
                if let SelectionState::Node(nid) = hit
                    && let Some(node) = app.project.model.as_ref().and_then(|m| m.node(nid))
                {
                    let (_, _, forward) = app.camera.basis();
                    start_drag_move = Some(crate::DragMoveState {
                        node_id: nid,
                        plane_normal: forward,
                        plane_point: [node.x, node.y, node.z],
                    });
                }
            }
            if let Some(dm) = start_drag_move {
                app.drag_move = Some(dm);
                app.box_select_start = None;
            } else {
                app.box_select_start =
                    if primary_action == Some(DragAction::BoxSelect) && !over_gizmo {
                        ctx.input(|i| i.pointer.press_origin())
                            .or_else(|| response.interact_pointer_pos())
                    } else {
                        None
                    };
            }
        }
        if response.dragged_by(egui::PointerButton::Primary) {
            let over_gizmo = response
                .interact_pointer_pos()
                .is_some_and(|p| gizmo_rect.contains(p));
            // Drag-to-move node: update scene position for visual feedback.
            if let Some(dm) = &app.drag_move
                && let Some(pos) = response.interact_pointer_pos()
            {
                let sx = pos.x as f64 - rect.min.x as f64;
                let sy = pos.y as f64 - rect.min.y as f64;
                if let Some(world) =
                    app.camera
                        .screen_to_plane(sx, sy, w, h, dm.plane_point, dm.plane_normal)
                    && let Some(scene) = &mut app.scene
                {
                    for (i, &nid) in scene.node_ids.iter().enumerate() {
                        if nid == dm.node_id {
                            scene.node_positions[i] = world;
                            break;
                        }
                    }
                }
            }
            match primary_action {
                // Alt + left drag slides the section-cut plane along its normal
                // (meaningful only once the cut is enabled — otherwise the drag
                // is inert, never a surprise selection).
                Some(DragAction::SectionCut) => {
                    if app.display.section_cut.enabled {
                        drag_section_cut(app, response.drag_delta(), w, h);
                    }
                }
                // Rubber band in progress — leave the camera untouched.
                Some(DragAction::BoxSelect) if app.box_select_start.is_some() && !over_gizmo => {}
                _ => {}
            }
        }
        if response.drag_stopped_by(egui::PointerButton::Primary) {
            // Drag-to-move node commit: write the final position to the model.
            if let Some(dm) = app.drag_move.take()
                && let Some(scene) = &app.scene
                && let Some(idx) = scene.node_ids.iter().position(|&nid| nid == dm.node_id)
            {
                let p = scene.node_positions[idx];
                app.apply_node_edit_keep_camera(dm.node_id, p[0], p[1], p[2]);
            }
            if let Some(start) = app.box_select_start.take() {
                let end = response
                    .interact_pointer_pos()
                    .or_else(|| ctx.input(|i| i.pointer.interact_pos()));
                if let Some(end) = end {
                    let local = |p: egui::Pos2| {
                        [
                            p.x as f64 - rect.min.x as f64,
                            p.y as f64 - rect.min.y as f64,
                        ]
                    };
                    let sr = ScreenRect::from_corners(local(start), local(end));
                    if !sr.is_click() {
                        // Shift or Ctrl/Cmd held ⇒ add to the existing
                        // selection; a plain box select replaces it.
                        // Alt held ⇒ crossing window (intersect vs. contain).
                        let add = ctx.input(|i| i.modifiers.command || i.modifiers.shift);
                        let crossing = ctx.input(|i| i.modifiers.alt);
                        if crossing {
                            app.box_select_crossing(sr, [w, h], add);
                        } else {
                            app.box_select(sr, [w, h], add);
                        }
                        app.quick_edit = None;
                        app.boundary_popup = None;
                    }
                }
            }
        }
        // Middle drag: pan, or orbit with Shift held.
        if response.dragged_by(egui::PointerButton::Middle) {
            let d = response.drag_delta();
            match drag_action(egui::PointerButton::Middle, mods) {
                Some(DragAction::Orbit) => app.camera.orbit(d.x as f64 * 0.01, d.y as f64 * 0.01),
                Some(DragAction::Pan) => {
                    let s = app.camera.distance * 0.0015;
                    app.camera.pan(d.x as f64 * s, d.y as f64 * s);
                }
                _ => {}
            }
        }
        // Right drag: pan.
        if response.dragged_by(egui::PointerButton::Secondary) {
            let d = response.drag_delta();
            let s = app.camera.distance * 0.0015;
            app.camera.pan(d.x as f64 * s, d.y as f64 * s);
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                app.camera.zoom(2.0_f64.powf(-scroll as f64 * 0.01));
            }
        }

        // ── Hover detection (P30) ──
        // Detect which entity is under the cursor for hover highlighting and
        // tooltip display.  Only active when the pointer is over the viewport
        // and no drag / box-select is in progress.
        if response.hovered()
            && app.drag_move.is_none()
            && app.box_select_start.is_none()
        {
            if let Some(pos) = response.interact_pointer_pos()
                && !gizmo_rect.contains(pos)
            {
                let local = [
                    pos.x as f64 - rect.min.x as f64,
                    pos.y as f64 - rect.min.y as f64,
                ];
                let hit = app.pick(local, [w, h]);
                app.hovered_entity = hit;
                // ── Snap detection (P33) ──
                app.active_snap = app.scene.as_ref().and_then(|scene| {
                    find_snap(
                        scene,
                        &app.camera,
                        local,
                        [w, h],
                        app.snap_settings,
                        SNAP_THRESHOLD_PX,
                    )
                });
            } else {
                app.hovered_entity = SelectionState::None;
                app.active_snap = None;
            }
        } else {
            app.hovered_entity = SelectionState::None;
            app.active_snap = None;
        }
        if ctx.input(|i| i.key_pressed(egui::Key::R)) {
            app.camera.reset();
        }
        // Escape closes the quick-edit / boundary popups first; then exits
        // insert-node / measure mode; only clears the selection when nothing
        // else is open.
        if ctx.input(|i| i.key_pressed(egui::Key::Escape))
            && app.quick_edit.is_none()
            && app.boundary_popup.is_none()
        {
            if app.insert_node_mode {
                app.insert_node_mode = false;
            } else if app.measure_mode != MeasureMode::None {
                app.measure_mode = MeasureMode::None;
                app.measure_staging.clear();
            } else {
                app.clear_selection();
            }
        }

        // ── Measure mode click handling (P31, P33 snap) ──
        // When a measure tool is active, clicks add a point to the staging
        // buffer.  With snapping (P33) the snap position is used; otherwise
        // the click must hit a node directly (P31 behaviour).
        if app.measure_mode != MeasureMode::None
            && response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            let mouse = [
                pos.x as f64 - rect.min.x as f64,
                pos.y as f64 - rect.min.y as f64,
            ];
            // Determine the point to stage: snap target first, then node pick.
            let stage_point = if let Some(snap) = app.active_snap {
                Some(snap.position)
            } else {
                let hit = app.pick(mouse, [w, h]);
                if let SelectionState::Node(nid) = hit
                    && let Some(model) = app.project.model.as_ref()
                    && let Some(node) = model.node(nid)
                {
                    Some([node.x, node.y, node.z])
                } else {
                    None
                }
            };
            if let Some(p) = stage_point {
                app.measure_staging.push(p);
                let needed = match app.measure_mode {
                    MeasureMode::Distance => 2,
                    MeasureMode::Angle => 3,
                    MeasureMode::None => 0,
                };
                if app.measure_staging.len() >= needed {
                    let pts = app.measure_staging.clone();
                    match app.measure_mode {
                        MeasureMode::Distance if pts.len() >= 2 => {
                            app.measure_annotations
                                .push(MeasureAnnotation::distance(pts[0], pts[1]));
                        }
                        MeasureMode::Angle if pts.len() >= 3 => {
                            if let Some(ann) = MeasureAnnotation::angle(pts[0], pts[1], pts[2]) {
                                app.measure_annotations.push(ann);
                            }
                        }
                        _ => {}
                    }
                    app.measure_staging.clear();
                }
            }
        }

        // ── Insert-node mode click handling (P3-16) ──
        // When interactive node insertion is active, a viewport click creates a
        // node at the snap position (if any) or at the grid-plane (y = 0)
        // intersection of the view ray.  Escape exits the mode.
        if app.insert_node_mode
            && response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            let mouse = [
                pos.x as f64 - rect.min.x as f64,
                pos.y as f64 - rect.min.y as f64,
            ];
            let world = if let Some(snap) = app.active_snap {
                Some(snap.position)
            } else {
                app.camera
                    .screen_to_plane(mouse[0], mouse[1], w, h, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            };
            if let Some([x, y, z]) = world
                && let Some(model) = app.project.model.as_ref()
            {
                let mut candidate = model.clone();
                match candidate.add_node(x, y, z) {
                    Ok(id) => {
                        app.commit_edit(candidate, format!("Add node N{}", id.0));
                        app.messages.push(AppMessage::info(format!(
                            "Added node N{} at ({:.3}, {:.3}, {:.3})",
                            id.0, x, y, z
                        )));
                    }
                    Err(e) => app.messages.push(AppMessage::error(e.message())),
                }
            }
        }

        // Selection on click — does NOT trigger solve.  Clicks on the view cube
        // are handled by the gizmo, not by picking.  A click in the viewport
        // also dismisses the quick-edit popup ("click away to close").
        //
        // Phase P6 modifiers: plain = replace, Shift = toggle, Ctrl/Cmd = add.
        //
        // Shells (B4b): a click on a shell **face** selects that shell
        // (replacing any node/member selection); a click on a node marker or a
        // member keeps the previous behaviour and clears the shell selection.
        // The two are therefore always distinguishable, and a click on empty
        // space behaves exactly as before.
        if response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
            && app.measure_mode == MeasureMode::None
            && !app.insert_node_mode
        {
            let mouse = [
                pos.x as f64 - rect.min.x as f64,
                pos.y as f64 - rect.min.y as f64,
            ];
            if app.select_solid_at(mouse, [w, h]) {
                // Solid selection replaces every other selection.
                app.clear_shell_selection();
            } else if !app.select_shell_at(mouse, [w, h]) {
                app.clear_solid_selection();
                app.clear_shell_selection();
                let hit = pick_at(app, pos, rect, w, h);
                match click_select(mods) {
                    ClickSelect::Toggle => app.select_toggle(hit),
                    ClickSelect::Add => app.select_add(hit),
                    ClickSelect::Replace => app.select_only(hit),
                }
            } else {
                app.clear_solid_selection();
            }
            app.quick_edit = None;
            app.boundary_popup = None;
        }

        // Double-click opens the quick-edit popup for the entity under the
        // cursor (Ctrl is not needed; a plain double-click).
        if response.double_clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            let hit = pick_at(app, pos, rect, w, h);
            app.open_quick_edit(hit, pos);
        }

        // Remember what was under the cursor when the context menu opens, so
        // its items stay stable while the menu is up, then draw the menu.
        if response.secondary_clicked()
            && let Some(pos) = response.interact_pointer_pos()
        {
            let hit = pick_at(app, pos, rect, w, h);
            app.ctx_menu_target = hit;
        }
        let menu_target = app.ctx_menu_target;
        response.context_menu(|ui| {
            viewport_context_menu(app, ui, menu_target);
        });

        let Some(scene) = &app.scene else {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "No model loaded",
                egui::FontId::proportional(16.0),
                pal.label,
            );
            painter.text(
                rect.min + egui::vec2(10.0, rect.height() - 10.0),
                egui::Align2::LEFT_BOTTOM,
                HELP_BINDINGS_EMPTY,
                egui::FontId::proportional(11.0),
                pal.help,
            );
            show_view_cube(app, ui, rect, &painter, pal);
            return;
        };

        // Determine whether to show base (undeformed) geometry.
        let show_base = app.display.mode != ResultViewMode::Deformed || app.display.show_undeformed;

        // Section-cut plane (Phase P5).  A cheap owned snapshot avoids holding
        // a borrow of `app` across the rest of the frame.  The **software**
        // path approximates the GPU clip distance by clipping member lines and
        // polyline segments at the plane and skipping fully-clipped markers.
        // The grid and global axes are exempt (drawn unclipped); the
        // internal-force diagram polylines (owned by `diagrams`) are not
        // clipped in software mode — see the module docs.
        //
        // Phase P7-1: the *capped* cut (a solid-looking fill over the opening)
        // is a GPU-only effect — it needs a second depth-tested pass over the
        // interior back faces, which the painter cannot do.  The Software
        // renderer therefore keeps this open-cut behaviour; the `Cap cut faces`
        // toggle is a no-op here.
        let cut = app.display.section_cut.clone();

        // Renderer selection (Phase P1): the GPU path draws grid / axes /
        // members / nodes into a depth-tested offscreen buffer and blits it
        // here; the software path keeps drawing them with the painter.
        let use_gpu = gl_renderer::mode() == RenderMode::Gpu;

        // Update cached stress field for non-VonMises stress quantities.
        {
            let quantity = app.display.contour_quantity;
            let needs_recompute = quantity.is_stress()
                && quantity != ContourQuantity::VonMises
                && app
                    .cached_stress_field
                    .as_ref()
                    .map_or(true, |(q, _)| *q != quantity);
            if needs_recompute {
                let field = {
                    let model = app.project.model.as_ref();
                    let result = app.analysis_result();
                    if let (Some(model), Some(result)) = (model, result) {
                        model
                            .to_frame_model()
                            .ok()
                            .and_then(|frame| app_state::compute_stress_field(&frame, result, quantity))
                    } else {
                        None
                    }
                };
                if let Some(field) = field {
                    app.cached_stress_field = Some((quantity, field));
                } else {
                    app.cached_stress_field = None;
                }
            }
        }

        // Resolve the active stress field for the selected contour quantity.
        let active_stress_field: Option<&[f64]> = if app.display.contour_quantity == ContourQuantity::VonMises {
            app.project.shell_von_mises()
        } else {
            app.cached_stress_field
                .as_ref()
                .filter(|(q, _)| *q == app.display.contour_quantity)
                .map(|(_, f)| f.as_slice())
        };

        if use_gpu {
            // Time-history animation: override the displacement field with
            // the current step's nodal displacements so the GPU deformed
            // shape tracks the TH playback instead of the static peak.
            let th_override: Option<Vec<f64>> =
                if app.animation.mode == AnimationMode::TimeHistory {
                    app.displacement_field()
                } else {
                    None
                };
            let geom = gl_renderer::GlGeometry::build(
                &app.camera,
                scene,
                &app.display,
                &app.selected,
                app.analysis_result(),
                th_override.as_deref(),
                active_stress_field,
                show_base,
                w / h,
                ctx.pixels_per_point(),
                pal,
            );
            let callback = egui_glow::CallbackFn::new(move |info, painter| {
                gl_renderer::paint(painter, &info, &geom);
            });
            painter.add(egui::PaintCallback {
                rect,
                callback: std::sync::Arc::new(callback),
            });

            // ── Hover overlay (P30): software highlight on top of GPU scene ──
            match app.hovered_entity {
                SelectionState::Node(nid) => {
                    if let Some(idx) = scene.node_ids.iter().position(|&id| id == nid)
                        && let Some(&pos) = scene.node_positions.get(idx)
                        && !app.display.is_node_hidden(nid)
                        && cut.keeps(pos)
                        && let Some(p) = app.camera.project(pos, w, h)
                    {
                        painter.circle_stroke(
                            scr(&p, rect),
                            8.0,
                            egui::Stroke::new(2.0_f32, pal.hover),
                        );
                    }
                }
                SelectionState::Member(mid) => {
                    if let Some(idx) = scene.member_ids.iter().position(|&id| id == mid)
                        && !app.display.is_member_hidden(mid)
                    {
                        let (ni, nj) = scene.member_nodes[idx];
                        let pi = scene.node_positions[ni];
                        let pj = scene.node_positions[nj];
                        if let Some((ca, cb)) = cut.clip_segment(pi, pj)
                            && let Some(pa) = app.camera.project(ca, w, h)
                            && let Some(pb) = app.camera.project(cb, w, h)
                        {
                            painter.line_segment(
                                [scr(&pa, rect), scr(&pb, rect)],
                                egui::Stroke::new(4.0_f32, pal.hover),
                            );
                        }
                    }
                }
                SelectionState::None => {}
            }
        } else if app.display.show_grid {
            // ── Draw grid (software) ──
            let gmin = -2.0;
            let gmax = 8.0;
            let step = 1.0;
            let mut i = gmin;
            while i <= gmax {
                if let (Some(a), Some(b)) = (
                    app.camera.project([gmin, 0.0, i], w, h),
                    app.camera.project([gmax, 0.0, i], w, h),
                ) {
                    painter.line_segment(
                        [scr(&a, rect), scr(&b, rect)],
                        egui::Stroke::new(1.0_f32, pal.grid),
                    );
                }
                if let (Some(a), Some(b)) = (
                    app.camera.project([i, 0.0, gmin], w, h),
                    app.camera.project([i, 0.0, gmax], w, h),
                ) {
                    painter.line_segment(
                        [scr(&a, rect), scr(&b, rect)],
                        egui::Stroke::new(1.0_f32, pal.grid),
                    );
                }
                i += step;
            }
        }

        // ── Draw global axes ──
        // The axis letters stay on the painter in both modes; the coloured
        // lines are drawn by GL only in GPU mode.
        if app.display.show_global_axes {
            if use_gpu {
                draw_axis_labels(&app.camera, w, h, rect, &painter, 1.0, pal);
            } else {
                draw_axes(&app.camera, w, h, rect, &painter, 1.0, pal);
            }
        }

        // ── Depth-sort members ──
        let order: Vec<usize> = (0..scene.n_members()).collect();

        // ── Draw shell faces (software renderer only; GPU draws lit quads) ──
        // Flat quads as translucent filled polygons in element node order, then
        // the boundary edges; drawn before the members / nodes so their markers
        // stay legible on top.  The section cut is a GPU-only effect (the
        // painter cannot depth-test), so software shells are not clipped.
        if show_base && !use_gpu {
            for quad in &scene.shells {
                let mut pts = [egui::Pos2::ZERO; 4];
                let mut complete = true;
                for (slot, &corner) in quad.corners.iter().enumerate() {
                    match app.camera.project(corner, w, h) {
                        Some(p) => pts[slot] = scr(&p, rect),
                        None => {
                            complete = false;
                            break;
                        }
                    }
                }
                if !complete {
                    continue;
                }
                let selected = scene.is_shell_selected(quad.id);
                let base = if selected { pal.selected } else { pal.member };
                let fill = egui::Color32::from_rgba_unmultiplied(
                    base.r(),
                    base.g(),
                    base.b(),
                    if selected { 90 } else { 55 },
                );
                painter.add(egui::Shape::convex_polygon(
                    pts.to_vec(),
                    fill,
                    egui::Stroke::NONE,
                ));
                let stroke = egui::Stroke::new(if selected { 2.5_f32 } else { 1.5_f32 }, base);
                for k in 0..4 {
                    painter.line_segment([pts[k], pts[(k + 1) % 4]], stroke);
                }
            }
        }

        // ── Draw undeformed members (software renderer only) ──
        if show_base && !use_gpu {
            for &mi in &order {
                if app.display.is_member_hidden(scene.member_ids[mi]) {
                    continue;
                }
                let (ni, nj) = scene.member_nodes[mi];
                let pi = scene.node_positions[ni];
                let pj = scene.node_positions[nj];
                // Clip the centreline at the section-cut plane (best effort).
                let Some((ca, cb)) = cut.clip_segment(pi, pj) else {
                    continue;
                };
                let Some(pa) = app.camera.project(ca, w, h) else {
                    continue;
                };
                let Some(pb) = app.camera.project(cb, w, h) else {
                    continue;
                };
                let is_sel = app.selected.contains_member(scene.member_ids[mi]);
                let is_hover = matches!(app.hovered_entity, SelectionState::Member(id) if id == scene.member_ids[mi]);
                let (wd, col) = if is_sel {
                    (4.0, pal.selected)
                } else if is_hover {
                    (3.5, pal.hover)
                } else {
                    (2.5, pal.member)
                };
                painter.line_segment(
                    [scr(&pa, rect), scr(&pb, rect)],
                    egui::Stroke::new(wd as f32, col),
                );
            }
        }

        // ── Draw undeformed nodes (software renderer only) ──
        if show_base && !use_gpu {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) {
                    continue;
                }
                if !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let is_sel = app.selected.contains_node(scene.node_ids[i]);
                let is_hover = matches!(app.hovered_entity, SelectionState::Node(id) if id == scene.node_ids[i]);
                let r = if is_sel { 7.0 } else if is_hover { 6.0 } else { 5.0 };
                let col = if is_sel { pal.selected } else if is_hover { pal.hover } else { pal.node };
                painter.circle_filled(scr(&p, rect), r, col);
            }
        }

        // ── Draw support symbols (Software only; GPU draws 3-D glyphs) ──
        // Fixed = square, Pinned = triangle, Custom = circle
        if show_base && !use_gpu {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) {
                    continue;
                }
                let Some(spec) = scene.node_supports.get(i).copied().flatten() else {
                    continue;
                };
                if !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let center = scr(&p, rect);
                let stroke = egui::Stroke::new(2.0_f32, pal.support);
                let label = if spec.is_fixed() {
                    "F".to_string()
                } else if spec.is_pinned() {
                    "P".to_string()
                } else {
                    format!("C{}", spec.n_constrained())
                };
                if spec.is_fixed() {
                    let half = 10.0_f32;
                    let sq =
                        egui::Rect::from_center_size(center, egui::vec2(half * 2.0, half * 2.0));
                    painter.rect_stroke(sq, 0.0, stroke);
                } else if spec.is_pinned() {
                    let r = 12.0_f32;
                    let p1 = center + egui::vec2(0.0, -r);
                    let p2 = center + egui::vec2(-r * 0.866, r * 0.5);
                    let p3 = center + egui::vec2(r * 0.866, r * 0.5);
                    painter.line_segment([p1, p2], stroke);
                    painter.line_segment([p2, p3], stroke);
                    painter.line_segment([p3, p1], stroke);
                } else {
                    painter.circle_stroke(center, 10.0, stroke);
                }
                painter.text(
                    center,
                    egui::Align2::CENTER_CENTER,
                    label,
                    egui::FontId::proportional(10.0),
                    pal.support,
                );
            }
        }

        // ── Draw load indicators (Software only; GPU draws 3-D arrows) ──
        if show_base && !use_gpu {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) {
                    continue;
                }
                let Some(load) = scene.node_loads.get(i).copied().flatten() else {
                    continue;
                };
                if load.is_zero() {
                    continue;
                }
                // The load symbol is anchored on the node; drop it when the
                // node is cut away.
                if !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let center = scr(&p, rect);

                let fmag = load.force_magnitude();
                if fmag > 1e-12 {
                    let dir = [load.fx / fmag, load.fy / fmag, load.fz / fmag];
                    let tip_world = [
                        pos[0] + dir[0] * 0.5,
                        pos[1] + dir[1] * 0.5,
                        pos[2] + dir[2] * 0.5,
                    ];
                    if let Some(p_tip) = app.camera.project(tip_world, w, h) {
                        let tip = scr(&p_tip, rect);
                        painter.line_segment([center, tip], egui::Stroke::new(2.5_f32, pal.load_f));
                        painter.circle_filled(tip, 4.0, pal.load_f);
                    }
                }

                let mmag = load.moment_magnitude();
                if mmag > 1e-12 {
                    painter.circle_stroke(
                        center + egui::vec2(14.0, -14.0),
                        6.0,
                        egui::Stroke::new(2.0_f32, pal.load_m),
                    );
                    painter.text(
                        center + egui::vec2(14.0, -14.0),
                        egui::Align2::CENTER_CENTER,
                        "M",
                        egui::FontId::proportional(8.0),
                        pal.load_m,
                    );
                }
            }
        }

        // ── Draw member distributed load indicators (Software only; GPU 3-D) ──
        if show_base && !use_gpu {
            for (mi, &_) in scene.member_nodes.iter().enumerate() {
                if app.display.is_member_hidden(scene.member_ids[mi]) {
                    continue;
                }
                let Some(load) = scene.member_loads.get(mi).copied().flatten() else {
                    continue;
                };
                if load.is_zero() || !load.is_finite() {
                    continue;
                }
                let (ni, nj) = scene.member_nodes[mi];
                let pi = scene.node_positions[ni];
                let pj = scene.node_positions[nj];
                let ref_vec = scene.member_ref_vecs[mi];

                let dx = pj[0] - pi[0];
                let dy = pj[1] - pi[1];
                let dz = pj[2] - pi[2];
                let len = dx.hypot(dy).hypot(dz);
                if len < 1e-12 {
                    continue;
                }
                let x_hat = [dx / len, dy / len, dz / len];
                let cross = [
                    x_hat[1] * ref_vec[2] - x_hat[2] * ref_vec[1],
                    x_hat[2] * ref_vec[0] - x_hat[0] * ref_vec[2],
                    x_hat[0] * ref_vec[1] - x_hat[1] * ref_vec[0],
                ];
                let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
                if cross_norm < 1e-12 {
                    continue;
                }
                let z_hat = [
                    cross[0] / cross_norm,
                    cross[1] / cross_norm,
                    cross[2] / cross_norm,
                ];
                let y_hat = [
                    z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
                    z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
                    z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
                ];

                let q_global = [
                    load.qx * x_hat[0] + load.qy * y_hat[0] + load.qz * z_hat[0],
                    load.qx * x_hat[1] + load.qy * y_hat[1] + load.qz * z_hat[1],
                    load.qx * x_hat[2] + load.qy * y_hat[2] + load.qz * z_hat[2],
                ];
                let qmag = q_global[0].hypot(q_global[1]).hypot(q_global[2]);
                if qmag < 1e-12 {
                    continue;
                }
                let dir = [q_global[0] / qmag, q_global[1] / qmag, q_global[2] / qmag];

                let arrow_len = 0.3 * len.min(1.0);
                let n_arrows = 5;
                for k in 1..n_arrows {
                    let t = k as f64 / n_arrows as f64;
                    let base = [pi[0] + t * dx, pi[1] + t * dy, pi[2] + t * dz];
                    if !cut.keeps(base) {
                        continue;
                    }
                    let tip = [
                        base[0] + dir[0] * arrow_len,
                        base[1] + dir[1] * arrow_len,
                        base[2] + dir[2] * arrow_len,
                    ];
                    let Some(p_base) = app.camera.project(base, w, h) else {
                        continue;
                    };
                    let Some(p_tip) = app.camera.project(tip, w, h) else {
                        continue;
                    };
                    let s_base = scr(&p_base, rect);
                    let s_tip = scr(&p_tip, rect);
                    painter
                        .line_segment([s_base, s_tip], egui::Stroke::new(2.0_f32, pal.member_load));
                    painter.circle_filled(s_tip, 3.0, pal.member_load);
                }
            }
        }

        // ── Draw member point load indicators (Software only; GPU 3-D arrows) ──
        if show_base && !use_gpu {
            for (mi, &_) in scene.member_nodes.iter().enumerate() {
                if app.display.is_member_hidden(scene.member_ids[mi]) {
                    continue;
                }
                let Some(loads) = scene.member_point_loads.get(mi) else {
                    continue;
                };
                if loads.is_empty() {
                    continue;
                }
                let (ni, nj) = scene.member_nodes[mi];
                let pi = scene.node_positions[ni];
                let pj = scene.node_positions[nj];
                let ref_vec = scene.member_ref_vecs[mi];

                let dx = pj[0] - pi[0];
                let dy = pj[1] - pi[1];
                let dz = pj[2] - pi[2];
                let len = dx.hypot(dy).hypot(dz);
                if len < 1e-12 {
                    continue;
                }
                let x_hat = [dx / len, dy / len, dz / len];
                let cross = [
                    x_hat[1] * ref_vec[2] - x_hat[2] * ref_vec[1],
                    x_hat[2] * ref_vec[0] - x_hat[0] * ref_vec[2],
                    x_hat[0] * ref_vec[1] - x_hat[1] * ref_vec[0],
                ];
                let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
                if cross_norm < 1e-12 {
                    continue;
                }
                let z_hat = [
                    cross[0] / cross_norm,
                    cross[1] / cross_norm,
                    cross[2] / cross_norm,
                ];
                let y_hat = [
                    z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
                    z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
                    z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
                ];

                for pl in loads {
                    if pl.is_zero() || !pl.is_finite() {
                        continue;
                    }
                    let f_global = [
                        pl.fx * x_hat[0] + pl.fy * y_hat[0] + pl.fz * z_hat[0],
                        pl.fx * x_hat[1] + pl.fy * y_hat[1] + pl.fz * z_hat[1],
                        pl.fx * x_hat[2] + pl.fy * y_hat[2] + pl.fz * z_hat[2],
                    ];
                    let fmag = f_global[0].hypot(f_global[1]).hypot(f_global[2]);
                    if fmag < 1e-12 {
                        continue;
                    }
                    let dir = [f_global[0] / fmag, f_global[1] / fmag, f_global[2] / fmag];

                    let base = [pi[0] + pl.xi * dx, pi[1] + pl.xi * dy, pi[2] + pl.xi * dz];
                    if !cut.keeps(base) {
                        continue;
                    }
                    let arrow_len = 0.25 * len.min(1.0);
                    let tip = [
                        base[0] + dir[0] * arrow_len,
                        base[1] + dir[1] * arrow_len,
                        base[2] + dir[2] * arrow_len,
                    ];
                    let Some(p_base) = app.camera.project(base, w, h) else {
                        continue;
                    };
                    let Some(p_tip) = app.camera.project(tip, w, h) else {
                        continue;
                    };
                    let s_base = scr(&p_base, rect);
                    let s_tip = scr(&p_tip, rect);
                    painter
                        .line_segment([s_base, s_tip], egui::Stroke::new(2.5_f32, pal.member_load));
                    painter.circle_filled(s_tip, 4.0, pal.member_load);
                }
            }
        }

        // ── Draw shell pressure indicators (Software only; GPU 3-D arrows) ──
        // One arrow per shell carrying a non-zero pressure in the active load
        // case: base at the quad's centroid, tip along `sign(p)·normal` — the
        // documented sign convention (a positive pressure along the element's
        // +normal, the right-hand rule of its node order).
        if show_base && !use_gpu {
            for index in 0..scene.n_shells() {
                let Some([base, tip]) = scene.shell_pressure_arrow(index) else {
                    continue;
                };
                let (Some(p_base), Some(p_tip)) = (
                    app.camera.project(base, w, h),
                    app.camera.project(tip, w, h),
                ) else {
                    continue;
                };
                let s_base = scr(&p_base, rect);
                let s_tip = scr(&p_tip, rect);
                painter.line_segment([s_base, s_tip], egui::Stroke::new(2.5_f32, pal.load_f));
                painter.circle_filled(s_tip, 4.0, pal.load_f);
            }
        }

        // ── Draw deformed shape (cubic Hermite beam curve) ──
        // Software only; in GPU mode the renderer sweeps the sampled curve as
        // depth-tested solids (see `GlGeometry::build`).
        if !use_gpu
            && app.display.mode == ResultViewMode::Deformed
            && let Some(disp) = app.displacement_field()
        {
            let scale = app.display.deformation_scale * app.display.animation_factor;
            let deformed = scene.deformed_positions(&disp, scale);
            let stroke = egui::Stroke::new(1.5_f32, pal.def_member);
            for &mi in &order {
                if app.display.is_member_hidden(scene.member_ids[mi]) {
                    continue;
                }
                // Sample the true beam curve (Hermite) member by member.
                let mut prev: Option<[f64; 3]> = None;
                let mut drawn = false;
                for s in 0..DEFORM_SAMPLES {
                    let xi = s as f64 / (DEFORM_SAMPLES - 1) as f64;
                    let Some(pos) = scene.member_deformed_point(mi, xi, &disp, scale) else {
                        break;
                    };
                    if let Some(q) = prev {
                        // Clip each curve segment at the section-cut plane.
                        if let Some((ca, cb)) = cut.clip_segment(q, pos)
                            && let (Some(pa), Some(pb)) =
                                (app.camera.project(ca, w, h), app.camera.project(cb, w, h))
                        {
                            painter.line_segment([scr(&pa, rect), scr(&pb, rect)], stroke);
                            drawn = true;
                        }
                    }
                    prev = Some(pos);
                }
                if !drawn {
                    // Degenerate local axes: fall back to the straight chord.
                    let (ni, nj) = scene.member_nodes[mi];
                    if let Some((ca, cb)) = cut.clip_segment(deformed[ni], deformed[nj])
                        && let (Some(pa), Some(pb)) =
                            (app.camera.project(ca, w, h), app.camera.project(cb, w, h))
                    {
                        painter.line_segment([scr(&pa, rect), scr(&pb, rect)], stroke);
                    }
                }
            }
            for (i, &pos) in deformed.iter().enumerate() {
                if scene
                    .node_ids
                    .get(i)
                    .is_some_and(|&id| app.display.is_node_hidden(id))
                {
                    continue;
                }
                if !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                painter.circle_filled(scr(&p, rect), 3.5, pal.def_node);
            }
        }

        // ── Draw displacement / contour color-coding ──
        // In GPU mode the member prisms are contoured by the renderer; only the
        // node markers (software) and the legend stay on the painter.

        if matches!(
            app.display.mode,
            ResultViewMode::Displacement | ResultViewMode::Contour
        ) && let Some(result) = app.analysis_result()
        {
            let is_contour = app.display.mode == ResultViewMode::Contour;
            let quantity = if is_contour {
                app.display.contour_quantity
            } else {
                ContourQuantity::Total
            };
            let mags = if quantity.is_stress() {
                active_stress_field
                    .map_or(vec![0.0; scene.n_nodes()], |f| f.to_vec())
            } else {
                contour_values(&result.displacements, scene.n_nodes(), quantity)
            };
            let max_mag = max_abs(&mags);
            let n_bands = app.display.contour_bands.max(1);
            // Contour snaps node colours to discrete bands; the plain
            // displacement mode keeps the continuous ramp.
            let field = is_contour.then(|| ContourField::from_values(mags.clone()));
            if !use_gpu {
                for (i, &mag) in mags.iter().enumerate() {
                    if app.display.is_node_hidden(scene.node_ids[i]) {
                        continue;
                    }
                    let &pos = &scene.node_positions[i];
                    if !cut.keeps(pos) {
                        continue;
                    }
                    let Some(p) = app.camera.project(pos, w, h) else {
                        continue;
                    };
                    let (col, radius) = match &field {
                        Some(field) => {
                            let band = field.band_index(i, n_bands).unwrap_or(0);
                            let [r, g, b] = contour_band_color(band, n_bands);
                            (egui::Color32::from_rgb(r, g, b), 6.0)
                        }
                        None => {
                            let t = normalize(mag, max_mag);
                            let [r, g, b] = magnitude_color(t);
                            (egui::Color32::from_rgb(r, g, b), (5.0 + t * 4.0) as f32)
                        }
                    };
                    painter.circle_filled(scr(&p, rect), radius, col);
                }
            }
            // Legend
            match &field {
                Some(field) => draw_contour_legend(
                    &painter,
                    rect,
                    field,
                    app.display.contour_quantity,
                    n_bands,
                    scene.n_shells() > 0,
                    &pal,
                ),
                None if max_mag > 0.0 => {
                    let ly = rect.min.y + 20.0;
                    let lx = rect.max.x - 180.0;
                    painter.text(
                        egui::pos2(lx, ly),
                        egui::Align2::LEFT_TOP,
                        format!("|u| max = {}", fmt_eng(max_mag)),
                        egui::FontId::proportional(11.0),
                        pal.label,
                    );
                    for j in 0..40 {
                        let t = j as f64 / 39.0;
                        let [r, g, b] = magnitude_color(t);
                        painter.line_segment(
                            [
                                egui::pos2(lx + j as f32 * 3.0, ly + 20.0),
                                egui::pos2(lx + j as f32 * 3.0, ly + 30.0),
                            ],
                            egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(r, g, b)),
                        );
                    }
                    painter.text(
                        egui::pos2(lx, ly + 32.0),
                        egui::Align2::LEFT_TOP,
                        "0",
                        egui::FontId::proportional(9.0),
                        pal.label,
                    );
                    painter.text(
                        egui::pos2(lx + 120.0, ly + 32.0),
                        egui::Align2::LEFT_TOP,
                        fmt_eng(max_mag),
                        egui::FontId::proportional(9.0),
                        pal.label,
                    );
                }
                None => {}
            }
        }

        // ── Draw reaction indicators (Software only; GPU draws 3-D arrows) ──
        if !use_gpu
            && app.display.mode == ResultViewMode::Reaction
            && let Some(result) = app.analysis_result()
        {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) {
                    continue;
                }
                let Some(_) = scene.node_supports.get(i).copied().flatten() else {
                    continue;
                };
                // Reaction symbols are anchored on the node.
                if !cut.keeps(pos) {
                    continue;
                }
                let fx = result.reactions.get(i * 6).copied().unwrap_or(0.0);
                let fy = result.reactions.get(i * 6 + 1).copied().unwrap_or(0.0);
                let fz = result.reactions.get(i * 6 + 2).copied().unwrap_or(0.0);
                let mx = result.reactions.get(i * 6 + 3).copied().unwrap_or(0.0);
                let my = result.reactions.get(i * 6 + 4).copied().unwrap_or(0.0);
                let mz = result.reactions.get(i * 6 + 5).copied().unwrap_or(0.0);

                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let center = scr(&p, rect);

                let fmag = (fx * fx + fy * fy + fz * fz).sqrt();
                if fmag > 1e-9 {
                    let dir = [fx / fmag, fy / fmag, fz / fmag];
                    let scale = 0.3_f64.min(fmag * 1e-3);
                    let tip_world = [
                        pos[0] + dir[0] * scale,
                        pos[1] + dir[1] * scale,
                        pos[2] + dir[2] * scale,
                    ];
                    if let Some(p_tip) = app.camera.project(tip_world, w, h) {
                        let tip = scr(&p_tip, rect);
                        painter
                            .line_segment([center, tip], egui::Stroke::new(3.0_f32, pal.support));
                        painter.circle_filled(tip, 5.0, pal.support);
                    }
                }

                let mmag = (mx * mx + my * my + mz * mz).sqrt();
                if mmag > 1e-9 {
                    painter.circle_stroke(
                        center + egui::vec2(14.0, -14.0),
                        7.0,
                        egui::Stroke::new(2.5_f32, pal.load_m),
                    );
                    painter.text(
                        center + egui::vec2(14.0, -14.0),
                        egui::Align2::CENTER_CENTER,
                        "R",
                        egui::FontId::proportional(8.0),
                        pal.load_m,
                    );
                }
            }
        }

        // ── Draw member end-force indicators (Software only; GPU 3-D arrows) ──
        if !use_gpu
            && app.display.mode == ResultViewMode::MemberEndForces
            && let (Some(mid), Some(result)) =
                (app.selected.primary().member_id(), app.analysis_result())
            && let Some(mi) = scene.member_index(mid)
            && !app.display.is_member_hidden(mid)
            && let Ok(f_global) = result.member_end_forces_global(mi)
        {
            let (ni, nj) = scene.member_nodes[mi];
            let pi = scene.node_positions[ni];
            let pj = scene.node_positions[nj];

            for (end, f) in [(pi, &f_global[0..3]), (pj, &f_global[6..9])] {
                let fx = f[0];
                let fy = f[1];
                let fz = f[2];
                let fmag = (fx * fx + fy * fy + fz * fz).sqrt();
                if fmag <= 1e-9 {
                    continue;
                }
                // End-force arrow is anchored at the member end.
                if !cut.keeps(end) {
                    continue;
                }
                let dir = [fx / fmag, fy / fmag, fz / fmag];
                let scale = 0.3_f64.min(fmag * 1e-3);
                let tip_world = [
                    end[0] + dir[0] * scale,
                    end[1] + dir[1] * scale,
                    end[2] + dir[2] * scale,
                ];
                let Some(p0) = app.camera.project(end, w, h) else {
                    continue;
                };
                let Some(p1) = app.camera.project(tip_world, w, h) else {
                    continue;
                };
                let c0 = scr(&p0, rect);
                let c1 = scr(&p1, rect);
                painter.line_segment([c0, c1], egui::Stroke::new(3.0_f32, pal.selected));
                painter.circle_filled(c1, 5.0, pal.selected);
            }
        }

        // ── Internal-force diagrams (N / V / M) ──
        // Software: the full painter diagram (polylines, hatching, labels,
        // legend).  GPU: the 3-D depth-tested line strips are emitted by the
        // renderer, so only the numeric labels + legend stay on the painter.
        if use_gpu {
            super::diagrams::show_diagram_labels(app, scene, rect, &painter);
        } else {
            super::diagrams::show_diagrams(app, scene, rect, &painter);
        }

        // ── Draw local axes for selected member (Software only; GPU triads) ──
        // Uses scene.member_local_axes (geometry-only, no analysis result needed).
        if !use_gpu
            && let Some(mid) = app.selected.primary().member_id()
            && app.display.show_local_axes
            && !app.display.is_member_hidden(mid)
            && let Some(mi) = scene.member_index(mid)
            && let Some((xh, yh, zh)) = scene.member_local_axes(mi)
            && let Some(mpos) = scene.member_midpoint(mi)
            && cut.keeps(mpos)
        {
            draw_local_axes(
                &app.camera,
                w,
                h,
                rect,
                &painter,
                mpos,
                [xh, yh, zh],
                0.5,
                pal,
            );
        }

        // ── Node labels ──
        if app.display.show_node_labels {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) {
                    continue;
                }
                if !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                painter.text(
                    scr(&p, rect) + egui::vec2(8.0, 0.0),
                    egui::Align2::LEFT_CENTER,
                    format!("N{}", scene.node_ids[i].0),
                    egui::FontId::proportional(10.0),
                    pal.label,
                );
            }
        }

        // ── Member / element labels ──
        if app.display.show_member_labels {
            for (mi, &(ni, nj)) in scene.member_nodes.iter().enumerate() {
                let Some(&pi) = scene.node_positions.get(ni) else {
                    continue;
                };
                let Some(&pj) = scene.node_positions.get(nj) else {
                    continue;
                };
                let mid = [
                    (pi[0] + pj[0]) * 0.5,
                    (pi[1] + pj[1]) * 0.5,
                    (pi[2] + pj[2]) * 0.5,
                ];
                if !cut.keeps(mid) {
                    continue;
                }
                let Some(p) = app.camera.project(mid, w, h) else {
                    continue;
                };
                let id = scene.member_ids.get(mi).map(|m| m.0).unwrap_or(mi as u32);
                painter.text(
                    scr(&p, rect),
                    egui::Align2::CENTER_CENTER,
                    format!("M{}", id),
                    egui::FontId::proportional(9.0),
                    pal.label,
                );
            }
            for shell in &scene.shells {
                let mut c = [0.0_f64; 3];
                let mut n = 0usize;
                for &ni in &shell.nodes {
                    if let Some(&pos) = scene.node_positions.get(ni) {
                        c[0] += pos[0];
                        c[1] += pos[1];
                        c[2] += pos[2];
                        n += 1;
                    }
                }
                if n == 0 {
                    continue;
                }
                let c = [c[0] / n as f64, c[1] / n as f64, c[2] / n as f64];
                if !cut.keeps(c) {
                    continue;
                }
                let Some(p) = app.camera.project(c, w, h) else {
                    continue;
                };
                painter.text(
                    scr(&p, rect),
                    egui::Align2::CENTER_CENTER,
                    format!("S{}", shell.id.0),
                    egui::FontId::proportional(9.0),
                    pal.label,
                );
            }
            for solid in &scene.solids {
                let mut c = [0.0_f64; 3];
                let mut n = 0usize;
                for &ni in &solid.nodes {
                    if let Some(&pos) = scene.node_positions.get(ni) {
                        c[0] += pos[0];
                        c[1] += pos[1];
                        c[2] += pos[2];
                        n += 1;
                    }
                }
                if n == 0 {
                    continue;
                }
                let c = [c[0] / n as f64, c[1] / n as f64, c[2] / n as f64];
                if !cut.keeps(c) {
                    continue;
                }
                let Some(p) = app.camera.project(c, w, h) else {
                    continue;
                };
                painter.text(
                    scr(&p, rect),
                    egui::Align2::CENTER_CENTER,
                    format!("V{}", solid.id.0),
                    egui::FontId::proportional(9.0),
                    pal.label,
                );
            }
        }

        // ── Mesh dialog: nodes the pending mesh will weld onto ──
        // Drawn from the dialog's cached dry run (real welded ids), so the
        // seam is visible before the mesh is committed.
        super::mesh::paint_seam_nodes(app, &painter, rect, pal.selected);

        // ── Help text ──
        painter.text(
            rect.min + egui::vec2(10.0, rect.height() - 10.0),
            egui::Align2::LEFT_BOTTOM,
            HELP_BINDINGS,
            egui::FontId::proportional(11.0),
            pal.help,
        );

        // ── Box-select rubber band (drawn over the scene) ──
        if let Some(start) = app.box_select_start
            && response.dragged_by(egui::PointerButton::Primary)
            && let Some(cur) = response.interact_pointer_pos()
        {
            let band = egui::Rect::from_two_pos(start, cur);
            painter.rect_filled(band, 0.0, pal.band_fill);
            painter.rect_stroke(band, 0.0, egui::Stroke::new(1.0_f32, pal.band_stroke));
        }

        // ── Section-cut plane indicator (both renderers) ──
        draw_section_cut_plane(app, scene, rect, &painter, w, h, pal);

        // ── In-place result value labels (P32) ──
        draw_result_values(app, scene, rect, &painter, w, h, pal);

        // ── View cube (bottom-right) ──
        show_view_cube(app, ui, rect, &painter, pal);

        // ── Measurement annotations (P31) ──
        draw_measurements(app, rect, &painter, w, h, pal);

        // ── Snap indicator (P33) ──
        draw_snap_indicator(app, rect, &painter, w, h, pal);

        // ── Hover tooltip (P30) ──
        if let Some(model) = app.project.model.as_ref()
            && let Some(text) = hover_tooltip_text(model, app.hovered_entity)
        {
            response.on_hover_text(text);
        }
    }
}

// ── Helpers ─────────────────────────────────────────────────────────────

/// Find the nearest snap target under the cursor (P33).
///
/// Candidates are projected to screen space and compared by pixel distance
/// to `mouse_screen`, so the threshold is zoom-independent.  Returns the
/// closest candidate within `threshold_px`, or `None`.
fn find_snap(
    scene: &ViewportScene,
    camera: &Camera3D,
    mouse_screen: [f64; 2],
    wh: [f64; 2],
    settings: SnapSettings,
    threshold_px: f64,
) -> Option<SnapTarget> {
    if !settings.is_any() {
        return None;
    }
    let (w, h) = (wh[0], wh[1]);
    let mut best: Option<(f64, SnapTarget)> = None;

    let mut consider = |pos: [f64; 3], kind: SnapKind, node_id: Option<_>| {
        let Some(sp) = camera.project(pos, w, h) else {
            return;
        };
        let dx = sp.x - mouse_screen[0];
        let dy = sp.y - mouse_screen[1];
        let dist = dx.hypot(dy);
        if dist <= threshold_px
            && best.is_none_or(|(d, _)| dist < d)
        {
            best = Some((
                dist,
                SnapTarget {
                    position: pos,
                    kind,
                    node_id,
                },
            ));
        }
    };

    if settings.node {
        for (i, &pos) in scene.node_positions.iter().enumerate() {
            consider(pos, SnapKind::Node, Some(scene.node_ids[i]));
        }
    }
    if settings.midpoint {
        for &(ni, nj) in &scene.member_nodes {
            let Some(&pi) = scene.node_positions.get(ni) else {
                continue;
            };
            let Some(&pj) = scene.node_positions.get(nj) else {
                continue;
            };
            let mid = [
                (pi[0] + pj[0]) * 0.5,
                (pi[1] + pj[1]) * 0.5,
                (pi[2] + pj[2]) * 0.5,
            ];
            consider(mid, SnapKind::Midpoint, None);
        }
    }
    if settings.grid {
        // Unproject the cursor onto the Y = 0 plane, then round X and Z to
        // the nearest grid intersection.
        if let Some(world) = camera.screen_to_plane(
            mouse_screen[0],
            mouse_screen[1],
            w,
            h,
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ) {
            let gx = (world[0] / SNAP_GRID_STEP).round() * SNAP_GRID_STEP;
            let gz = (world[2] / SNAP_GRID_STEP).round() * SNAP_GRID_STEP;
            consider([gx, 0.0, gz], SnapKind::Grid, None);
        }
    }

    best.map(|(_, t)| t)
}

/// Build the hover tooltip text for the given entity (P30).
///
/// Returns `None` when the entity does not exist in the model (stale hover
/// state after a model edit) or when no entity is hovered.
fn hover_tooltip_text(model: &EditModel, entity: SelectionState) -> Option<String> {
    match entity {
        SelectionState::Node(nid) => model.node(nid).map(|n| {
            let mut s = format!("N{}  ({:.3}, {:.3}, {:.3})", nid.0, n.x, n.y, n.z);
            if let Some(spec) = model.support(nid) {
                s.push_str(&format!("\nSupport: {}", spec.label()));
            }
            s
        }),
        SelectionState::Member(mid) => model.member(mid).map(|m| {
            let length = model.member_length(mid).unwrap_or(0.0);
            let mut s = format!("M{}  L = {:.3} m", mid.0, length);
            if let Some(sid) = m.section_id
                && let Some(sec) = model.section(sid)
            {
                s.push_str(&format!("\nSection: {}", sec.name));
            }
            if let Some(maid) = m.material_id
                && let Some(mat) = model.material(maid)
            {
                s.push_str(&format!("\nMaterial: {}", mat.name));
            }
            s.push_str(&format!(
                "\nA = {:.3e} m\u{00b2}  Iy = {:.3e} m\u{2074}  Iz = {:.3e} m\u{2074}",
                m.section.area(),
                m.section.iy(),
                m.section.iz(),
            ));
            s
        }),
        SelectionState::None => None,
    }
}

/// Draw measurement annotations and staging indicators in the viewport (P31).
fn draw_measurements(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    w: f64,
    h: f64,
    pal: ViewportPalette,
) {
    let stroke = egui::Stroke::new(2.0_f32, pal.hover);
    let font = egui::FontId::proportional(12.0);

    // Persistent annotations.
    for ann in &app.measure_annotations {
        match ann.kind {
            MeasureKind::Distance => {
                if ann.points.len() < 2 {
                    continue;
                }
                let pts: Vec<egui::Pos2> = ann
                    .points
                    .iter()
                    .filter_map(|p| app.camera.project(*p, w, h).map(|sp| scr(&sp, rect)))
                    .collect();
                if pts.len() < 2 {
                    continue;
                }
                painter.line_segment([pts[0], pts[1]], stroke);
                let mid = pts[0] + (pts[1] - pts[0]) * 0.5;
                let label = format!("d = {:.3} m", ann.value);
                painter.text(
                    mid + egui::vec2(6.0, -6.0),
                    egui::Align2::LEFT_TOP,
                    label,
                    font.clone(),
                    pal.label,
                );
            }
            MeasureKind::Angle => {
                if ann.points.len() < 3 {
                    continue;
                }
                let pts: Vec<egui::Pos2> = ann
                    .points
                    .iter()
                    .filter_map(|p| app.camera.project(*p, w, h).map(|sp| scr(&sp, rect)))
                    .collect();
                if pts.len() < 3 {
                    continue;
                }
                painter.line_segment([pts[0], pts[1]], stroke);
                painter.line_segment([pts[1], pts[2]], stroke);
                let label = format!("{:.1}\u{00b0}", ann.value);
                painter.text(
                    pts[1] + egui::vec2(8.0, -8.0),
                    egui::Align2::LEFT_TOP,
                    label,
                    font.clone(),
                    pal.label,
                );
            }
        }
    }

    // Staging points (in-progress measurement).
    if app.measure_mode != MeasureMode::None && !app.measure_staging.is_empty() {
        for &p in &app.measure_staging {
            if let Some(sp) = app.camera.project(p, w, h) {
                let center = scr(&sp, rect);
                painter.circle_stroke(center, 6.0, egui::Stroke::new(2.0_f32, pal.hover));
            }
        }
        // Connect staged points with a preview line.
        if app.measure_staging.len() >= 2 {
            let pts: Vec<egui::Pos2> = app
                .measure_staging
                .iter()
                .filter_map(|p| app.camera.project(*p, w, h).map(|sp| scr(&sp, rect)))
                .collect();
            for w2 in pts.windows(2) {
                painter.line_segment(
                    [w2[0], w2[1]],
                    egui::Stroke::new(1.5_f32, pal.hover),
                );
            }
        }
    }

    // Status text (top-left).
    if app.measure_mode != MeasureMode::None {
        let needed = match app.measure_mode {
            MeasureMode::Distance => 2,
            MeasureMode::Angle => 3,
            MeasureMode::None => 0,
        };
        let have = app.measure_staging.len();
        let (name, unit) = match app.measure_mode {
            MeasureMode::Distance => ("Distance", "click 2 nodes"),
            MeasureMode::Angle => ("Angle", "click 3 nodes (A, vertex, B)"),
            MeasureMode::None => return,
        };
        let text = format!("Measure {name}: {unit}  ({have}/{needed})  \u{2014}  Esc to cancel");
        painter.text(
            rect.min + egui::vec2(10.0, 6.0),
            egui::Align2::LEFT_TOP,
            text,
            egui::FontId::proportional(12.0),
            pal.hover,
        );
    }

    // Insert-node mode status text (P3-16).
    if app.insert_node_mode {
        let text = "Add Node: click in viewport to place  \u{2014}  Esc to exit";
        painter.text(
            rect.min + egui::vec2(10.0, 6.0),
            egui::Align2::LEFT_TOP,
            text,
            egui::FontId::proportional(12.0),
            pal.hover,
        );
    }
}

/// Draw result value labels in the viewport (P32).
///
/// When `show_result_values` is on and a result is available, numeric
/// values are drawn next to nodes (displacement / reaction / contour) or
/// members (end forces) depending on the active result view mode.
fn draw_result_values(
    app: &ViewportApp,
    scene: &ViewportScene,
    rect: egui::Rect,
    painter: &egui::Painter,
    w: f64,
    h: f64,
    pal: ViewportPalette,
) {
    if !app.display.show_result_values {
        return;
    }
    let Some(result) = app.analysis_result() else {
        return;
    };
    let cut = &app.display.section_cut;
    let font = egui::FontId::proportional(10.0);
    let col = pal.label;
    let offset = egui::vec2(8.0, -4.0);

    match app.display.mode {
        ResultViewMode::Deformed | ResultViewMode::Displacement => {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) || !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let ux = result.displacements.get(i * 6).copied().unwrap_or(0.0);
                let uy = result.displacements.get(i * 6 + 1).copied().unwrap_or(0.0);
                let uz = result.displacements.get(i * 6 + 2).copied().unwrap_or(0.0);
                let mag = ux.hypot(uy).hypot(uz) * 1000.0;
                painter.text(
                    scr(&p, rect) + offset,
                    egui::Align2::LEFT_TOP,
                    format!("{:.3} mm", mag),
                    font.clone(),
                    col,
                );
            }
        }
        ResultViewMode::Reaction => {
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) || !cut.keeps(pos) {
                    continue;
                }
                if scene.node_supports.get(i).copied().flatten().is_none() {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let fx = result.reactions.get(i * 6).copied().unwrap_or(0.0);
                let fy = result.reactions.get(i * 6 + 1).copied().unwrap_or(0.0);
                let fz = result.reactions.get(i * 6 + 2).copied().unwrap_or(0.0);
                let mag = fx.hypot(fy).hypot(fz) / 1000.0;
                painter.text(
                    scr(&p, rect) + offset,
                    egui::Align2::LEFT_TOP,
                    format!("{:.2} kN", mag),
                    font.clone(),
                    col,
                );
            }
        }
        ResultViewMode::Contour => {
            let values = contour_values(
                &result.displacements,
                scene.n_nodes(),
                app.display.contour_quantity,
            );
            let unit = if app.display.contour_quantity.is_stress() {
                "Pa"
            } else {
                "m"
            };
            for (i, &pos) in scene.node_positions.iter().enumerate() {
                if app.display.is_node_hidden(scene.node_ids[i]) || !cut.keeps(pos) {
                    continue;
                }
                let Some(p) = app.camera.project(pos, w, h) else {
                    continue;
                };
                let v = values.get(i).copied().unwrap_or(0.0);
                painter.text(
                    scr(&p, rect) + offset,
                    egui::Align2::LEFT_TOP,
                    format!("{:.4} {}", v, unit),
                    font.clone(),
                    col,
                );
            }
        }
        ResultViewMode::MemberEndForces => {
            for (mi, &(ni, nj)) in scene.member_nodes.iter().enumerate() {
                if app.display.is_member_hidden(scene.member_ids[mi]) {
                    continue;
                }
                let Ok(forces) = result.member_end_forces_global(mi) else {
                    continue;
                };
                if forces.len() < 12 {
                    continue;
                }
                let fi = [
                    forces[0].hypot(forces[1]).hypot(forces[2]) / 1000.0,
                    forces[6].hypot(forces[7]).hypot(forces[8]) / 1000.0,
                ];
                for (end, &nidx) in [ni, nj].iter().enumerate() {
                    let Some(&pos) = scene.node_positions.get(nidx) else {
                        continue;
                    };
                    if !cut.keeps(pos) {
                        continue;
                    }
                    let Some(p) = app.camera.project(pos, w, h) else {
                        continue;
                    };
                    painter.text(
                        scr(&p, rect) + offset,
                        egui::Align2::LEFT_TOP,
                        format!("{:.2} kN", fi[end]),
                        font.clone(),
                        col,
                    );
                }
            }
        }
        ResultViewMode::Model => {}
    }
}

fn scr(p: &ScreenPos, rect: egui::Rect) -> egui::Pos2 {
    egui::pos2(rect.min.x + p.x as f32, rect.min.y + p.y as f32)
}

fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if l.is_finite() && l > 1e-12 {
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 0.0]
    }
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// In-plane orthonormal basis `(u, v)` for a plane with unit normal `n`.
fn plane_basis(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let reference = if n[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize3(cross3(n, reference));
    let v = cross3(n, u);
    (u, v)
}

/// Draw the banded contour legend: a horizontal swatch per band with the
/// numeric value range underneath.
///
/// The band colours come from [`contour_band_color`], which samples the same
/// ramp the members/nodes use, so the legend and geometry always agree.
///
/// `has_shells` adds the shell **no-data** key: a grey swatch labelled
/// `— no shell data`.  Shell corners that belong to no shell (or carry no
/// finite result) are drawn in that grey rather than the ramp, so "no data" is
/// never mistaken for "zero".
fn draw_contour_legend(
    painter: &egui::Painter,
    rect: egui::Rect,
    field: &ContourField,
    quantity: ContourQuantity,
    n_bands: usize,
    has_shells: bool,
    pal: &ViewportPalette,
) {
    let (Some(lo), Some(hi)) = (field.min(), field.max()) else {
        return;
    };
    let lx = rect.max.x - 200.0;
    let ly = rect.min.y + 20.0;
    painter.text(
        egui::pos2(lx, ly),
        egui::Align2::LEFT_TOP,
        format!("{} contour ({n_bands} bands)", quantity.label()),
        egui::FontId::proportional(11.0),
        pal.label,
    );
    let bar_y = ly + 20.0;
    let bar_w = 160.0;
    let band_w = bar_w / n_bands as f32;
    for j in 0..n_bands {
        let [r, g, b] = contour_band_color(j, n_bands);
        let x0 = lx + j as f32 * band_w;
        painter.rect_filled(
            egui::Rect::from_min_size(egui::pos2(x0, bar_y), egui::vec2(band_w, 12.0)),
            0.0,
            egui::Color32::from_rgb(r, g, b),
        );
    }
    painter.text(
        egui::pos2(lx, bar_y + 14.0),
        egui::Align2::LEFT_TOP,
        fmt_eng(lo),
        egui::FontId::proportional(9.0),
        pal.label,
    );
    painter.text(
        egui::pos2(lx + bar_w, bar_y + 14.0),
        egui::Align2::RIGHT_TOP,
        fmt_eng(hi),
        egui::FontId::proportional(9.0),
        pal.label,
    );
    if has_shells {
        // Shell no-data key: same grey the renderer uses for a shell corner
        // that has no shell value.  Never part of the blue→red ramp.
        let [r, g, b] = viewport_poc::scene::SHELL_NO_DATA_RGB;
        let key_y = bar_y + 30.0;
        painter.rect_filled(
            egui::Rect::from_min_size(egui::pos2(lx, key_y), egui::vec2(14.0, 9.0)),
            0.0,
            egui::Color32::from_rgb(r, g, b),
        );
        painter.text(
            egui::pos2(lx + 18.0, key_y),
            egui::Align2::LEFT_TOP,
            "— no shell data",
            egui::FontId::proportional(9.0),
            pal.label,
        );
    }
}

/// Draw a visual marker at the active snap point (P33).
///
/// Different shapes per snap kind: green diamond for grid, cyan circle for
/// node, magenta square for midpoint.  A small label shows the coordinates.
fn draw_snap_indicator(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    w: f64,
    h: f64,
    pal: ViewportPalette,
) {
    let Some(snap) = app.active_snap else {
        return;
    };
    let Some(sp) = app.camera.project(snap.position, w, h) else {
        return;
    };
    let centre = scr(&sp, rect);
    let radius = 6.0_f32;
    let (color, label) = match snap.kind {
        SnapKind::Grid => (egui::Color32::from_rgb(80, 220, 100), "G"),
        SnapKind::Node => (egui::Color32::from_rgb(100, 210, 255), "N"),
        SnapKind::Midpoint => (egui::Color32::from_rgb(220, 100, 220), "M"),
    };
    match snap.kind {
        SnapKind::Grid => {
            let d = radius;
            let points = [
                centre + egui::vec2(0.0, -d),
                centre + egui::vec2(d, 0.0),
                centre + egui::vec2(0.0, d),
                centre + egui::vec2(-d, 0.0),
            ];
            painter.add(egui::Shape::convex_polygon(
                points.to_vec(),
                color.linear_multiply(0.3),
                egui::Stroke::new(1.5_f32, color),
            ));
        }
        SnapKind::Node => {
            painter.circle_stroke(centre, radius, egui::Stroke::new(2.0_f32, color));
            painter.circle_filled(centre, 2.0, color);
        }
        SnapKind::Midpoint => {
            let r = radius * 0.8;
            painter.rect_filled(
                egui::Rect::from_center_size(centre, egui::vec2(r * 2.0, r * 2.0)),
                0.0,
                color.linear_multiply(0.3),
            );
            painter.rect_stroke(
                egui::Rect::from_center_size(centre, egui::vec2(r * 2.0, r * 2.0)),
                0.0,
                egui::Stroke::new(1.5_f32, color),
            );
        }
    }
    painter.text(
        centre + egui::vec2(radius + 2.0, -radius),
        egui::Align2::LEFT_TOP,
        format!(
            "{} ({:.2}, {:.2}, {:.2})",
            label, snap.position[0], snap.position[1], snap.position[2]
        ),
        egui::FontId::proportional(10.0),
        pal.label,
    );
}

/// Draw a translucent indicator for the active section-cut plane.
///
/// A painter overlay, so it works in both renderers: a quad spanning the
/// model bounding box, centred on the point of the plane nearest the model
/// centre.  Skipped when the cut is off or any corner projects behind the
/// camera.
fn draw_section_cut_plane(
    app: &ViewportApp,
    scene: &ViewportScene,
    rect: egui::Rect,
    painter: &egui::Painter,
    w: f64,
    h: f64,
    pal: ViewportPalette,
) {
    let cut = &app.display.section_cut;
    if !cut.enabled {
        return;
    }
    let Some(n) = cut.unit_normal() else {
        return;
    };
    let (bmin, bmax) = scene.bounding_box();
    let center = [
        (bmin[0] + bmax[0]) * 0.5,
        (bmin[1] + bmax[1]) * 0.5,
        (bmin[2] + bmax[2]) * 0.5,
    ];
    // Nearest point of the plane to the model centre.
    let sd = n[0] * center[0] + n[1] * center[1] + n[2] * center[2] - cut.offset;
    let pc = [
        center[0] - sd * n[0],
        center[1] - sd * n[1],
        center[2] - sd * n[2],
    ];
    let (u, v) = plane_basis(n);
    let extent = ((bmax[0] - bmin[0])
        .hypot(bmax[1] - bmin[1])
        .hypot(bmax[2] - bmin[2]))
    .max(1.0)
        * 0.6;
    let corners = [
        [
            pc[0] - u[0] * extent - v[0] * extent,
            pc[1] - u[1] * extent - v[1] * extent,
            pc[2] - u[2] * extent - v[2] * extent,
        ],
        [
            pc[0] + u[0] * extent - v[0] * extent,
            pc[1] + u[1] * extent - v[1] * extent,
            pc[2] + u[2] * extent - v[2] * extent,
        ],
        [
            pc[0] + u[0] * extent + v[0] * extent,
            pc[1] + u[1] * extent + v[1] * extent,
            pc[2] + u[2] * extent + v[2] * extent,
        ],
        [
            pc[0] - u[0] * extent + v[0] * extent,
            pc[1] - u[1] * extent + v[1] * extent,
            pc[2] - u[2] * extent + v[2] * extent,
        ],
    ];
    let mut pts = Vec::with_capacity(4);
    for c in corners {
        let Some(p) = app.camera.project(c, w, h) else {
            return;
        };
        pts.push(scr(&p, rect));
    }
    painter.add(egui::Shape::convex_polygon(
        pts,
        pal.plane_fill,
        egui::Stroke::new(1.0_f32, pal.plane_stroke),
    ));
}

/// Alt + primary-drag: slide the section-cut plane along its normal.
///
/// The offset advances by the component of the drag along the screen-space
/// direction of the normal, converted to world units at the plane's depth
/// (first-order — accurate enough for a drag).  Clamped to the scene range.
fn drag_section_cut(app: &mut ViewportApp, delta: egui::Vec2, w: f64, h: f64) {
    let Some(n) = app.display.section_cut.unit_normal() else {
        return;
    };
    let offset = app.display.section_cut.offset;
    let base = [n[0] * offset, n[1] * offset, n[2] * offset];
    let tip = [base[0] + n[0], base[1] + n[1], base[2] + n[2]];
    let (Some(p0), Some(p1)) = (
        app.camera.project(base, w, h),
        app.camera.project(tip, w, h),
    ) else {
        return;
    };
    let sx = p1.x - p0.x;
    let sy = p1.y - p0.y;
    let len = (sx * sx + sy * sy).sqrt();
    if !len.is_finite() || len < 1e-6 {
        return;
    }
    // `len` screen pixels corresponds to one world unit at the plane's depth.
    let amount = (delta.x as f64 * sx / len + delta.y as f64 * sy / len) / len;
    if !amount.is_finite() {
        return;
    }
    app.display.section_cut.offset += amount;
    app.sync_section_cut();
}

/// Hit-test the viewport at `pos` (screen points) using the CPU picker.
fn pick_at(app: &ViewportApp, pos: egui::Pos2, rect: egui::Rect, w: f64, h: f64) -> SelectionState {
    app.pick(
        [
            pos.x as f64 - rect.min.x as f64,
            pos.y as f64 - rect.min.y as f64,
        ],
        [w, h],
    )
}

/// Bottom-right square reserved for the view-cube gizmo.
fn view_cube_rect(rect: egui::Rect) -> egui::Rect {
    egui::Rect::from_min_size(
        egui::pos2(
            rect.max.x - VIEW_CUBE_SIZE - VIEW_CUBE_MARGIN,
            rect.max.y - VIEW_CUBE_SIZE - VIEW_CUBE_MARGIN,
        ),
        egui::vec2(VIEW_CUBE_SIZE, VIEW_CUBE_SIZE),
    )
}

/// Right-click context menu, with items depending on `target`.
fn viewport_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, target: SelectionState) {
    match target {
        SelectionState::Node(id) => {
            ui.label(egui::RichText::new(format!("Node N{}", id.0)).strong());
            ui.separator();
            let target = SelectionState::Node(id);
            let multi = app.selected.contains_state(target) && app.selected.len() > 1;
            let del_label = if multi {
                format!("Delete selection ({})", app.selected.len())
            } else {
                "Delete node".to_string()
            };
            if ui.button(del_label).clicked() {
                app.delete_target_or_selection(target);
                ui.close_menu();
            }
            let hide_label = if multi { "Hide selection" } else { "Hide node" };
            if ui.button(hide_label).clicked() {
                app.hide_target_or_selection(target);
                ui.close_menu();
            }
            if ui.button("Hide others").clicked() {
                app.select_only(target);
                app.hide_others_for_selection();
                ui.close_menu();
            }
            if ui.button("Show all").clicked() {
                app.show_all_hidden();
                ui.close_menu();
            }
            ui.separator();
            // Geometry editing.
            if ui.button("Copy").clicked() {
                app.copy_selection();
                ui.close_menu();
            }
            if ui.button("Duplicate").clicked() {
                app.duplicate_selection();
                ui.close_menu();
            }
            if ui.button("Translate\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::Translate {
                    dx: 0.0,
                    dy: 0.0,
                    dz: 0.0,
                });
                ui.close_menu();
            }
            if ui.button("Mirror\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::Mirror {
                    axis: crate::MirrorAxis::Yz,
                    mode: crate::MirrorMode::Copy,
                    custom: false,
                    px: 0.0,
                    py: 0.0,
                    pz: 0.0,
                    nx: 1.0,
                    ny: 0.0,
                    nz: 0.0,
                });
                ui.close_menu();
            }
            if ui.button("Rotate\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::Rotate {
                    axis: crate::RotateAxis::Z,
                    angle_deg: 90.0,
                    mode: crate::MirrorMode::Copy,
                    custom: false,
                    px: 0.0,
                    py: 0.0,
                    pz: 0.0,
                    ax: 0.0,
                    ay: 0.0,
                    az: 1.0,
                });
                ui.close_menu();
            }
            if ui.button("Align\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::Align {
                    axis: crate::AlignAxis::Z,
                    value: 0.0,
                });
                ui.close_menu();
            }
            ui.separator();
            if ui.button("Add support\u{2026}").clicked() {
                app.select_and_open(SelectionState::Node(id), WorkModule::Model);
                ui.close_menu();
            }
            if ui.button("Add nodal load\u{2026}").clicked() {
                app.select_and_open(SelectionState::Node(id), WorkModule::Load);
                ui.close_menu();
            }
            ui.separator();
            if ui.button("Zoom to node").clicked() {
                app.zoom_to_node(id);
                ui.close_menu();
            }
        }
        SelectionState::Member(id) => {
            ui.label(egui::RichText::new(format!("Member M{}", id.0)).strong());
            ui.separator();
            let target = SelectionState::Member(id);
            let multi = app.selected.contains_state(target) && app.selected.len() > 1;
            let del_label = if multi {
                format!("Delete selection ({})", app.selected.len())
            } else {
                "Delete member".to_string()
            };
            if ui.button(del_label).clicked() {
                app.delete_target_or_selection(target);
                ui.close_menu();
            }
            let hide_label = if multi {
                "Hide selection"
            } else {
                "Hide member"
            };
            if ui.button(hide_label).clicked() {
                app.hide_target_or_selection(target);
                ui.close_menu();
            }
            if ui.button("Hide others").clicked() {
                app.select_only(target);
                app.hide_others_for_selection();
                ui.close_menu();
            }
            if ui.button("Show all").clicked() {
                app.show_all_hidden();
                ui.close_menu();
            }
            ui.separator();
            // Geometry editing.
            if ui.button("Copy").clicked() {
                app.copy_selection();
                ui.close_menu();
            }
            if ui.button("Duplicate").clicked() {
                app.duplicate_selection();
                ui.close_menu();
            }
            if ui.button("Divide\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::Divide { n: 2 });
                ui.close_menu();
            }
            if ui.button("Convert type\u{2026}").clicked() {
                app.transform_dialog = Some(crate::TransformDialog::ConvertElement {
                    kind: crate::ElementKind::Truss,
                });
                ui.close_menu();
            }
            ui.separator();
            if ui.button("Assign section\u{2026}").clicked() {
                app.select_and_open(SelectionState::Member(id), WorkModule::Properties);
                ui.close_menu();
            }
            if ui.button("Add member load\u{2026}").clicked() {
                app.select_and_open(SelectionState::Member(id), WorkModule::Load);
                ui.close_menu();
            }
            if ui.button("Show end forces").clicked() {
                app.show_member_end_forces(id);
                ui.close_menu();
            }
            ui.separator();
            if ui.button("Zoom to member").clicked() {
                app.zoom_to_member(id);
                ui.close_menu();
            }
        }
        SelectionState::None => {
            if ui.button("Fit").clicked() {
                app.fit_view();
                ui.close_menu();
            }
            if ui.button("Show all").clicked() {
                app.show_all_hidden();
                ui.close_menu();
            }
            ui.separator();
            let mut grid = app.display.show_grid;
            if ui.checkbox(&mut grid, "Ground grid").changed() {
                app.display.show_grid = grid;
            }
            let mut labels = app.display.show_node_labels;
            if ui.checkbox(&mut labels, "Node labels").changed() {
                app.display.show_node_labels = labels;
            }
            let mut mlabels = app.display.show_member_labels;
            if ui.checkbox(&mut mlabels, "Element labels").changed() {
                app.display.show_member_labels = mlabels;
            }
            let mut axes = app.display.show_local_axes;
            if ui.checkbox(&mut axes, "Local axes").changed() {
                app.display.show_local_axes = axes;
            }
        }
    }
}

/// Axis letter labels only (GPU mode draws the coloured lines itself).
fn draw_axis_labels(
    cam: &Camera3D,
    w: f64,
    h: f64,
    rect: egui::Rect,
    painter: &egui::Painter,
    len: f64,
    pal: ViewportPalette,
) {
    for (end, col, lbl) in [
        ([len, 0.0, 0.0], pal.axis_x, "X"),
        ([0.0, len, 0.0], pal.axis_y, "Y"),
        ([0.0, 0.0, len], pal.axis_z, "Z"),
    ] {
        if let Some(p1) = cam.project(end, w, h) {
            painter.text(
                scr(&p1, rect),
                egui::Align2::CENTER_CENTER,
                lbl,
                egui::FontId::proportional(12.0),
                col,
            );
        }
    }
}

fn draw_axes(
    cam: &Camera3D,
    w: f64,
    h: f64,
    rect: egui::Rect,
    painter: &egui::Painter,
    len: f64,
    pal: ViewportPalette,
) {
    let origin = [0.0, 0.0, 0.0];
    let Some(p0) = cam.project(origin, w, h) else {
        return;
    };
    for (end, col, lbl) in [
        ([len, 0.0, 0.0], pal.axis_x, "X"),
        ([0.0, len, 0.0], pal.axis_y, "Y"),
        ([0.0, 0.0, len], pal.axis_z, "Z"),
    ] {
        if let Some(p1) = cam.project(end, w, h) {
            painter.line_segment(
                [scr(&p0, rect), scr(&p1, rect)],
                egui::Stroke::new(2.5_f32, col),
            );
            painter.text(
                scr(&p1, rect),
                egui::Align2::CENTER_CENTER,
                lbl,
                egui::FontId::proportional(12.0),
                col,
            );
        }
    }
}

fn draw_local_axes(
    cam: &Camera3D,
    w: f64,
    h: f64,
    rect: egui::Rect,
    painter: &egui::Painter,
    origin: [f64; 3],
    axes: [[f64; 3]; 3],
    len: f64,
    pal: ViewportPalette,
) {
    let Some(p0) = cam.project(origin, w, h) else {
        return;
    };
    for (axis, col, lbl) in [
        (axes[0], pal.axis_x, "x"),
        (axes[1], pal.axis_y, "y"),
        (axes[2], pal.axis_z, "z"),
    ] {
        let end = [
            origin[0] + axis[0] * len,
            origin[1] + axis[1] * len,
            origin[2] + axis[2] * len,
        ];
        if let Some(p1) = cam.project(end, w, h) {
            painter.line_segment(
                [scr(&p0, rect), scr(&p1, rect)],
                egui::Stroke::new(2.0_f32, col),
            );
            painter.text(
                scr(&p1, rect),
                egui::Align2::CENTER_CENTER,
                lbl,
                egui::FontId::proportional(11.0),
                col,
            );
        }
    }
}

// ── View cube (orientation gizmo) ───────────────────────────────────────

/// One face of the view cube (world-space normal + corners + target view).
struct CubeFace {
    normal: [f64; 3],
    corners: [[f64; 3]; 4],
    label: &'static str,
    view: StandardView,
}

/// The six axis-aligned faces.  Corners run around the face (order only
/// matters for filling, which uses a winding-independent polygon test).
const CUBE_FACES: [CubeFace; 6] = [
    CubeFace {
        normal: [0.0, 0.0, 1.0],
        corners: [
            [-1.0, -1.0, 1.0],
            [1.0, -1.0, 1.0],
            [1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0],
        ],
        label: "F",
        view: StandardView::Front,
    },
    CubeFace {
        normal: [0.0, 0.0, -1.0],
        corners: [
            [1.0, -1.0, -1.0],
            [-1.0, -1.0, -1.0],
            [-1.0, 1.0, -1.0],
            [1.0, 1.0, -1.0],
        ],
        label: "B",
        view: StandardView::Back,
    },
    CubeFace {
        normal: [1.0, 0.0, 0.0],
        corners: [
            [1.0, -1.0, 1.0],
            [1.0, -1.0, -1.0],
            [1.0, 1.0, -1.0],
            [1.0, 1.0, 1.0],
        ],
        label: "R",
        view: StandardView::Right,
    },
    CubeFace {
        normal: [-1.0, 0.0, 0.0],
        corners: [
            [-1.0, -1.0, -1.0],
            [-1.0, -1.0, 1.0],
            [-1.0, 1.0, 1.0],
            [-1.0, 1.0, -1.0],
        ],
        label: "L",
        view: StandardView::Left,
    },
    CubeFace {
        normal: [0.0, 1.0, 0.0],
        corners: [
            [-1.0, 1.0, 1.0],
            [1.0, 1.0, 1.0],
            [1.0, 1.0, -1.0],
            [-1.0, 1.0, -1.0],
        ],
        label: "T",
        view: StandardView::Top,
    },
    CubeFace {
        normal: [0.0, -1.0, 0.0],
        corners: [
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, -1.0, 1.0],
            [-1.0, -1.0, 1.0],
        ],
        label: "D",
        view: StandardView::Bottom,
    },
];

/// One mid-edge snap of the view cube (Phase P7-2).
///
/// `a` / `b` are corner indices into [`cube_corner`] (bit 0 = x, bit 1 = y,
/// bit 2 = z, set = +1), so an edge always joins two corners that differ in
/// exactly one bit.  Clicking the edge snaps to the 45° two-axis `view`.
struct CubeEdge {
    a: usize,
    b: usize,
    view: StandardView,
}

/// The twelve cube edges and the mid-edge view each one snaps to.
const CUBE_EDGES: [CubeEdge; 12] = [
    CubeEdge {
        a: 6,
        b: 7,
        view: StandardView::FrontTop,
    },
    CubeEdge {
        a: 4,
        b: 5,
        view: StandardView::FrontBottom,
    },
    CubeEdge {
        a: 5,
        b: 7,
        view: StandardView::FrontRight,
    },
    CubeEdge {
        a: 4,
        b: 6,
        view: StandardView::FrontLeft,
    },
    CubeEdge {
        a: 2,
        b: 3,
        view: StandardView::BackTop,
    },
    CubeEdge {
        a: 0,
        b: 1,
        view: StandardView::BackBottom,
    },
    CubeEdge {
        a: 1,
        b: 3,
        view: StandardView::BackRight,
    },
    CubeEdge {
        a: 0,
        b: 2,
        view: StandardView::BackLeft,
    },
    CubeEdge {
        a: 3,
        b: 7,
        view: StandardView::TopRight,
    },
    CubeEdge {
        a: 2,
        b: 6,
        view: StandardView::TopLeft,
    },
    CubeEdge {
        a: 1,
        b: 5,
        view: StandardView::BottomRight,
    },
    CubeEdge {
        a: 0,
        b: 4,
        view: StandardView::BottomLeft,
    },
];

/// Corner `i` of the unit cube (`[-1, 1]³`); bit layout documented on
/// [`CubeEdge`].
fn cube_corner(i: usize) -> [f64; 3] {
    [
        if i & 1 == 0 { -1.0 } else { 1.0 },
        if i & 2 == 0 { -1.0 } else { 1.0 },
        if i & 4 == 0 { -1.0 } else { 1.0 },
    ]
}

/// Draw the view cube and handle its interactions.
///
/// The cube is drawn with the camera's own basis (a small orthographic
/// projection of the world axes), so it rotates with the view.  Clicking a
/// visible face snaps to that standard view; clicking a **mid-edge**
/// (Phase P7-2) snaps to the edge's 45° two-axis view; clicking a corner
/// snaps to `Iso`; dragging the gizmo orbits the camera.  Reuses
/// [`Camera3D::set_view`] / [`ViewportApp::set_standard_view`], so it never
/// bypasses the existing view machinery.
fn show_view_cube(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    let region = view_cube_rect(rect);
    if !rect.contains_rect(region) {
        return;
    }

    painter.rect_filled(region, 4.0, pal.cube_panel);
    painter.rect_stroke(region, 4.0, egui::Stroke::new(1.0_f32, pal.cube_border));

    let (forward, right, up) = app.camera.basis();
    let eye_dir = [-forward[0], -forward[1], -forward[2]];
    let light = project::normalize([0.35, 0.85, 0.45]);
    let center = region.center();
    let scale = VIEW_CUBE_SIZE as f64 * 0.24;
    let project_dir = |w: [f64; 3]| -> egui::Pos2 {
        let x = project::dot(w, right);
        let y = project::dot(w, up);
        egui::pos2(center.x + (x * scale) as f32, center.y - (y * scale) as f32)
    };

    let mut face_polys: Vec<(StandardView, [egui::Pos2; 4])> = Vec::new();
    for face in &CUBE_FACES {
        if project::dot(face.normal, eye_dir) <= 1e-6 {
            continue; // back-facing
        }
        let pts = [
            project_dir(face.corners[0]),
            project_dir(face.corners[1]),
            project_dir(face.corners[2]),
            project_dir(face.corners[3]),
        ];
        let lit = 0.45 + 0.55 * project::dot(face.normal, light).max(0.0);
        let shade = |c: u8| (c as f64 * lit).clamp(0.0, 255.0) as u8;
        let fill = egui::Color32::from_rgb(
            shade(pal.cube_face.r()),
            shade(pal.cube_face.g()),
            shade(pal.cube_face.b()),
        );
        painter.add(egui::Shape::convex_polygon(
            pts.to_vec(),
            fill,
            egui::Stroke::new(1.0_f32, pal.cube_border),
        ));
        let centroid = egui::pos2(
            (pts[0].x + pts[1].x + pts[2].x + pts[3].x) * 0.25,
            (pts[0].y + pts[1].y + pts[2].y + pts[3].y) * 0.25,
        );
        painter.text(
            centroid,
            egui::Align2::CENTER_CENTER,
            face.label,
            egui::FontId::proportional(13.0),
            pal.cube_text,
        );
        face_polys.push((face.view, pts));
    }

    // The eight cube corners map to the isometric view.
    let corners: Vec<egui::Pos2> = (0..8).map(|i| project_dir(cube_corner(i))).collect();

    // Mid-edge snap zones (Phase P7-2): a visible edge is drawn with a faint
    // highlight so the 45° two-axis zones read as clickable, and is hit-tested
    // with a screen-space band around its projected segment.
    let mut edge_segments: Vec<(StandardView, egui::Pos2, egui::Pos2)> = Vec::with_capacity(12);
    for edge in &CUBE_EDGES {
        let a = cube_corner(edge.a);
        let b = cube_corner(edge.b);
        // Visible when the edge midpoint faces the camera (both adjacent
        // faces contribute; at the exact silhouette either answer is fine).
        let mid = [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
        if project::dot(mid, eye_dir) <= 0.0 {
            continue;
        }
        let (pa, pb) = (project_dir(a), project_dir(b));
        painter.line_segment([pa, pb], egui::Stroke::new(2.5_f32, pal.cube_edge));
        edge_segments.push((edge.view, pa, pb));
    }

    let response = ui.interact(
        region,
        ui.id().with("view_cube"),
        egui::Sense::click_and_drag(),
    );
    if response.dragged() {
        let d = response.drag_delta();
        app.camera.orbit(d.x as f64 * 0.02, d.y as f64 * 0.02);
    } else if response.clicked()
        && let Some(pos) = response.interact_pointer_pos()
        && let Some(view) = cube_pick(pos, &corners, &edge_segments, &face_polys)
    {
        app.set_standard_view(view);
    }
    // Hover names the snap target under the cursor.
    if response.hovered()
        && let Some(view) = response
            .interact_pointer_pos()
            .and_then(|pos| cube_pick(pos, &corners, &edge_segments, &face_polys))
    {
        response.on_hover_text(format!("{} view — click to snap", view.label()));
    }
}

/// Resolve a position on the view cube to the view it snaps to.
///
/// Priority: a corner zone snaps to `Iso`, then a mid-edge band snaps to the
/// edge's 45° two-axis view, then a face interior snaps to the face view.
/// Returns `None` when `pos` misses every zone.
fn cube_pick(
    pos: egui::Pos2,
    corners: &[egui::Pos2],
    edge_segments: &[(StandardView, egui::Pos2, egui::Pos2)],
    face_polys: &[(StandardView, [egui::Pos2; 4])],
) -> Option<StandardView> {
    if corners
        .iter()
        .any(|c| c.distance(pos) < CUBE_CORNER_SNAP_PX)
    {
        return Some(StandardView::Iso);
    }
    for (view, a, b) in edge_segments {
        if dist_to_segment(pos, *a, *b) <= CUBE_EDGE_SNAP_PX {
            return Some(*view);
        }
    }
    for (view, poly) in face_polys {
        if point_in_poly(pos, poly) {
            return Some(*view);
        }
    }
    None
}

/// Screen-space distance (points) from `p` to the segment `a`–`b`.
fn dist_to_segment(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> f32 {
    let ab = b - a;
    let len2 = ab.length_sq();
    let t = if len2 <= 1e-12 {
        0.0
    } else {
        ((p - a).dot(ab) / len2).clamp(0.0, 1.0)
    };
    (a + ab * t - p).length()
}

/// Even-odd (winding-independent) point-in-polygon test.
fn point_in_poly(p: egui::Pos2, poly: &[egui::Pos2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = (poly[i].x as f64, poly[i].y as f64);
        let (xj, yj) = (poly[j].x as f64, poly[j].y as f64);
        let crosses = ((yi > p.y as f64) != (yj > p.y as f64))
            && ((p.x as f64) < (xj - xi) * (p.y as f64 - yi) / (yj - yi) + xi);
        if crosses {
            inside = !inside;
        }
        j = i;
    }
    inside
}

// ── Double-click quick edit ─────────────────────────────────────────────

/// Draw the double-click quick-edit popup, if one is open.
///
/// A node offers `x / y / z`; a member offers its `i / j` nodes plus the
/// section numbers, reusing the shared [`MemberEditBuffer`](crate::MemberEditBuffer)
/// and the inspector's apply path so no edit mechanics are duplicated.  Closing
/// happens on Escape, the title-bar ✕, the Close button, or a viewport click.
pub fn show_quick_edit(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut qe) = app.quick_edit.take() else {
        return;
    };
    let target = qe.target;
    let mut open = true;
    let mut apply = false;
    let mut close = false;

    egui::Window::new("Quick edit")
        .id(egui::Id::new("quick_edit_popup"))
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .default_pos(qe.anchor + egui::vec2(14.0, 14.0))
        .show(ctx, |ui| {
            match target {
                SelectionState::Node(id) => {
                    ui.label(egui::RichText::new(format!("Node N{}", id.0)).strong());
                    egui::Grid::new("quick_node_grid")
                        .num_columns(2)
                        .spacing([8.0, 4.0])
                        .show(ui, |ui| {
                            ui.label("x:");
                            ui.add(egui::DragValue::new(&mut qe.x).speed(0.1).range(-1e6..=1e6));
                            ui.end_row();
                            ui.label("y:");
                            ui.add(egui::DragValue::new(&mut qe.y).speed(0.1).range(-1e6..=1e6));
                            ui.end_row();
                            ui.label("z:");
                            ui.add(egui::DragValue::new(&mut qe.z).speed(0.1).range(-1e6..=1e6));
                            ui.end_row();
                        });
                }
                SelectionState::Member(id) => {
                    ui.label(egui::RichText::new(format!("Member M{}", id.0)).strong());
                    ui.horizontal(|ui| {
                        ui.label("N i:");
                        ui.add(egui::TextEdit::singleline(&mut qe.node_i).desired_width(48.0));
                        ui.label("N j:");
                        ui.add(egui::TextEdit::singleline(&mut qe.node_j).desired_width(48.0));
                    });
                    ui.separator();
                    ui.label("Section / material:");
                    egui::Grid::new("quick_section_grid")
                        .num_columns(2)
                        .spacing([8.0, 3.0])
                        .show(ui, |ui| {
                            ui.label("E:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.e)
                                    .speed(1e8)
                                    .range(1.0..=1e12),
                            );
                            ui.end_row();
                            ui.label("G:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.g)
                                    .speed(1e8)
                                    .range(1.0..=1e12),
                            );
                            ui.end_row();
                            ui.label("A:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.area)
                                    .speed(1e-5)
                                    .range(1e-12..=1.0),
                            );
                            ui.end_row();
                            ui.label("Iy:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.iy)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                            ui.label("Iz:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.iz)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                            ui.label("J:");
                            ui.add(
                                egui::DragValue::new(&mut app.member_edit.j)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                        });
                }
                SelectionState::None => {}
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Apply").clicked() {
                    apply = true;
                }
                if ui.button("Close").clicked() {
                    close = true;
                }
            });
        });

    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    if !open {
        close = true;
    }

    if apply {
        app.quick_edit = Some(qe);
        app.apply_quick_edit();
    } else if !close {
        app.quick_edit = Some(qe);
    }
}

// ── Boundary quick-add popups (ribbon group) ────────────────────────────

/// Draw the Boundary quick-add popup, if one is open.
///
/// Mirrors the double-click quick-edit popup: a small non-collapsible window
/// anchored near the cursor.  **Support** / **Node Load** target the primary
/// selected node, **Mem Load** the primary selected member.  Apply delegates
/// to the shared [`ViewportApp`] edit paths (`apply_support_quick`,
/// `apply_nodal_load_quick`, `apply_member_load_quick`), so every popup write
/// is a single undoable [`commit_edit`](ViewportApp::commit_edit) — no edit
/// mechanics are duplicated here.
///
/// Closing: Escape, the title-bar ✕, the Close button, a successful Apply,
/// or a viewport click.  A failed Apply (invalid input) keeps the popup open
/// and shows the error both inside the popup and in the Messages dock.
pub fn show_boundary_popup(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut pop) = app.boundary_popup.take() else {
        return;
    };
    let mut open = true;
    let mut close = false;
    let mut apply = false;

    egui::Window::new(boundary_title(&pop))
        .id(egui::Id::new("boundary_popup"))
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .default_pos(pop.anchor() + egui::vec2(14.0, 14.0))
        .show(ctx, |ui| {
            boundary_body(app, ui, &mut pop, &mut apply, &mut close)
        });

    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    if !open {
        close = true;
    }

    if apply {
        let result = match &pop {
            BoundaryPopup::Support { node, spec, .. } => app.apply_support_quick(*node, *spec),
            BoundaryPopup::NodeLoad { node, load, .. } => app.apply_nodal_load_quick(*node, *load),
            BoundaryPopup::MemLoad {
                member,
                qx,
                qy,
                qz,
                add_point,
                xi,
                fx,
                fy,
                fz,
                ..
            } => {
                let point = if *add_point {
                    Some(MemberPointLoad3D::new(*xi, *fx, *fy, *fz))
                } else {
                    None
                };
                app.apply_member_load_quick(*member, *qx, *qy, *qz, point)
            }
            BoundaryPopup::ElasticLink {
                node_i,
                node_j,
                stiffness,
                ref_vec,
                ..
            } => app.apply_elastic_link_quick(*node_i, *node_j, *stiffness, *ref_vec),
            BoundaryPopup::RigidLink { master, slave, .. } => {
                app.apply_rigid_link_quick(*master, *slave)
            }
        };
        match result {
            Ok(()) => close = true,
            Err(msg) => pop.set_error(msg),
        }
    }
    if !close {
        app.boundary_popup = Some(pop);
    }
}

/// Popup window title naming the target entity.
fn boundary_title(pop: &BoundaryPopup) -> String {
    match pop {
        BoundaryPopup::Support { node, .. } => format!("Add support \u{2014} Node N{}", node.0),
        BoundaryPopup::NodeLoad { node, .. } => {
            format!("Add nodal load \u{2014} Node N{}", node.0)
        }
        BoundaryPopup::MemLoad { member, .. } => {
            format!("Add member load \u{2014} Member M{}", member.0)
        }
        BoundaryPopup::ElasticLink { node_i, node_j, .. } => {
            format!(
                "Add elastic link \u{2014} N{} \u{2013} N{}",
                node_i.0, node_j.0
            )
        }
        BoundaryPopup::RigidLink { master, slave, .. } => {
            format!(
                "Add rigid link \u{2014} N{} \u{2192} N{}",
                master.0, slave.0
            )
        }
    }
}

/// Popup contents: the per-kind editors plus Apply / Close.
fn boundary_body(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    pop: &mut BoundaryPopup,
    apply: &mut bool,
    close: &mut bool,
) {
    let text = TextPalette::for_theme(app.dark_mode);
    if let Some(err) = pop.error() {
        ui.label(egui::RichText::new(err).color(text.error));
    }
    match pop {
        BoundaryPopup::Support { spec, .. } => {
            ui.label("Support type:");
            ui.horizontal(|ui| {
                for (label, preset) in [
                    ("Fixed", SupportSpec::fixed as fn() -> SupportSpec),
                    ("Pinned", SupportSpec::pinned),
                    ("Custom", SupportSpec::free),
                ] {
                    if ui.selectable_label(spec.label() == label, label).clicked() {
                        *spec = preset();
                    }
                }
            });
            ui.label("DOFs (checked = constrained to 0):");
            for dof in Dof3D::ALL {
                let mut constrained = spec.dof(dof).is_some();
                if ui.checkbox(&mut constrained, dof.name()).changed() {
                    spec.set_dof(dof, if constrained { Some(0.0) } else { None });
                }
            }
        }
        BoundaryPopup::NodeLoad { load, .. } => {
            ui.label("Nodal load (global coords, N and N\u{00b7}m):");
            egui::Grid::new("boundary_nodal_load_grid")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    ui.strong("Force (N)");
                    ui.strong("Moment (N\u{00b7}m)");
                    ui.end_row();
                    for (axis, f, m) in [
                        ("x", &mut load.fx, &mut load.mx),
                        ("y", &mut load.fy, &mut load.my),
                        ("z", &mut load.fz, &mut load.mz),
                    ] {
                        ui.label(format!("{axis}:"));
                        ui.add(egui::DragValue::new(f).speed(100.0).range(-1e12..=1e12));
                        ui.label(format!("{axis}:"));
                        ui.add(egui::DragValue::new(m).speed(100.0).range(-1e12..=1e12));
                        ui.end_row();
                    }
                });
        }
        BoundaryPopup::MemLoad {
            qx,
            qy,
            qz,
            add_point,
            xi,
            fx,
            fy,
            fz,
            ..
        } => {
            ui.label("Uniform load (local coords, N/m):");
            egui::Grid::new("boundary_member_load_grid")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    for (label, value) in [
                        ("qx (axial):", qx),
                        ("qy (transverse):", qy),
                        ("qz (transverse):", qz),
                    ] {
                        ui.label(label);
                        ui.add(egui::DragValue::new(value).speed(100.0).range(-1e8..=1e8));
                        ui.end_row();
                    }
                });
            ui.checkbox(add_point, "Add a point load");
            if *add_point {
                ui.label("Point load (local coords, N):");
                egui::Grid::new("boundary_point_load_grid")
                    .num_columns(2)
                    .spacing([8.0, 3.0])
                    .show(ui, |ui| {
                        ui.label("xi (position):");
                        ui.add(
                            egui::DragValue::new(xi)
                                .speed(0.05)
                                .range(0.0..=1.0)
                                .fixed_decimals(2),
                        );
                        ui.end_row();
                        ui.label("fx (axial):");
                        ui.add(egui::DragValue::new(fx).speed(100.0).range(-1e8..=1e8));
                        ui.end_row();
                        ui.label("fy (transverse):");
                        ui.add(egui::DragValue::new(fy).speed(100.0).range(-1e8..=1e8));
                        ui.end_row();
                        ui.label("fz (transverse):");
                        ui.add(egui::DragValue::new(fz).speed(100.0).range(-1e8..=1e8));
                        ui.end_row();
                    });
            }
        }
        BoundaryPopup::ElasticLink {
            stiffness, ref_vec, ..
        } => {
            ui.label("Stiffness (local axes; leave 0 for a pure axial spring):");
            egui::Grid::new("boundary_spring_stiffness_grid")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    for (label, value) in [
                        ("axial (N/m):", &mut stiffness.axial),
                        ("shear y (N/m):", &mut stiffness.shear_y),
                        ("shear z (N/m):", &mut stiffness.shear_z),
                        ("torsion (N\u{00b7}m/rad):", &mut stiffness.torsion),
                        ("bending y (N\u{00b7}m/rad):", &mut stiffness.bending_y),
                        ("bending z (N\u{00b7}m/rad):", &mut stiffness.bending_z),
                    ] {
                        ui.label(label);
                        ui.add(egui::DragValue::new(value).speed(1.0e6).range(0.0..=1e15));
                        ui.end_row();
                    }
                });
            ui.label("Orientation reference vector (use Z when not vertical):");
            ui.horizontal(|ui| {
                for value in ref_vec.iter_mut() {
                    ui.add(egui::DragValue::new(value).speed(0.1).range(-1.0..=1.0));
                }
            });
        }
        BoundaryPopup::RigidLink { master, slave, .. } => {
            ui.label("Rigid master\u{2013}slave link:");
            ui.label(
                "The slave node's 6 DOFs are fully tied to the master's \
                 through the rigid-body transformation \
                 (t_s = t_m + \u{03b8}_m \u{00d7} r, \u{03b8}_s = \u{03b8}_m).",
            );
            ui.separator();
            ui.label("Master node (independent):");
            node_combo(app, ui, master);
            ui.label("Slave node (dependent):");
            node_combo(app, ui, slave);
            if master == slave {
                ui.label(
                    egui::RichText::new("Master and slave must be different nodes")
                        .color(text.error),
                );
            }
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button("Apply").clicked() {
            *apply = true;
        }
        if ui.button("Close").clicked() {
            *close = true;
        }
    });
}

/// A combo box for picking a node from the loaded model.
fn node_combo(app: &ViewportApp, ui: &mut egui::Ui, current: &mut NodeId) {
    let Some(model) = app.project.model.as_ref() else {
        ui.label(format!("N{}", current.0));
        return;
    };
    let nodes: Vec<NodeId> = model.nodes().iter().map(|n| n.id).collect();
    let selected = format!("N{}", current.0);
    egui::ComboBox::from_id_salt(format!("node_combo_{}", current.0))
        .selected_text(&selected)
        .show_ui(ui, |ui| {
            for &id in &nodes {
                if ui
                    .selectable_label(id == *current, format!("N{}", id.0))
                    .clicked()
                {
                    *current = id;
                }
            }
        });
}

/// Transform dialog (translate / mirror / linear array).
pub fn show_transform_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(dialog) = app.transform_dialog.take() else {
        return;
    };
    let mut open = true;
    let mut dialog = dialog;
    let mut apply = false;
    egui::Window::new("Transform")
        .open(&mut open)
        .resizable(false)
        .collapsible(false)
        .show(ctx, |ui| match &mut dialog {
            crate::TransformDialog::Translate { dx, dy, dz } => {
                ui.heading("Translate Selection");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("\u{394}x:");
                    ui.add(egui::DragValue::new(dx).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("\u{394}y:");
                    ui.add(egui::DragValue::new(dy).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("\u{394}z:");
                    ui.add(egui::DragValue::new(dz).speed(0.1).range(-1e6..=1e6));
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("Apply").clicked() {
                        apply = true;
                    }
                });
            }
            crate::TransformDialog::Mirror {
                axis,
                mode,
                custom,
                px,
                py,
                pz,
                nx,
                ny,
                nz,
            } => {
                ui.heading("Mirror Selection");
                ui.add_space(4.0);
                ui.checkbox(custom, "Custom plane");
                if *custom {
                    ui.label("Point on plane:");
                    ui.horizontal(|ui| {
                        ui.label("px:");
                        ui.add(egui::DragValue::new(px).speed(0.1).range(-1e6..=1e6));
                        ui.label("py:");
                        ui.add(egui::DragValue::new(py).speed(0.1).range(-1e6..=1e6));
                        ui.label("pz:");
                        ui.add(egui::DragValue::new(pz).speed(0.1).range(-1e6..=1e6));
                    });
                    ui.label("Plane normal:");
                    ui.horizontal(|ui| {
                        ui.label("nx:");
                        ui.add(egui::DragValue::new(nx).speed(0.1).range(-1e6..=1e6));
                        ui.label("ny:");
                        ui.add(egui::DragValue::new(ny).speed(0.1).range(-1e6..=1e6));
                        ui.label("nz:");
                        ui.add(egui::DragValue::new(nz).speed(0.1).range(-1e6..=1e6));
                    });
                } else {
                    ui.horizontal(|ui| {
                        ui.label("Plane:");
                        ui.radio_value(axis, crate::MirrorAxis::Yz, "YZ (flip X)");
                        ui.radio_value(axis, crate::MirrorAxis::Xz, "XZ (flip Y)");
                        ui.radio_value(axis, crate::MirrorAxis::Xy, "XY (flip Z)");
                    });
                }
                ui.horizontal(|ui| {
                    ui.label("Mode:");
                    ui.radio_value(mode, crate::MirrorMode::Copy, "Copy (keep originals)");
                    ui.radio_value(mode, crate::MirrorMode::InPlace, "In-place (move)");
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("Apply").clicked() {
                        apply = true;
                    }
                });
            }
            crate::TransformDialog::Array { count, dx, dy, dz } => {
                ui.heading("Linear Array");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Copies:");
                    ui.add(egui::DragValue::new(count).range(1..=1000));
                });
                ui.horizontal(|ui| {
                    ui.label("\u{394}x:");
                    ui.add(egui::DragValue::new(dx).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("\u{394}y:");
                    ui.add(egui::DragValue::new(dy).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("\u{394}z:");
                    ui.add(egui::DragValue::new(dz).speed(0.1).range(-1e6..=1e6));
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("Apply").clicked() {
                        apply = true;
                    }
                });
            }
            crate::TransformDialog::Rotate {
                axis,
                angle_deg,
                mode,
                custom,
                px,
                py,
                pz,
                ax,
                ay,
                az,
            } => {
                ui.heading("Rotate Selection");
                ui.add_space(4.0);
                ui.checkbox(custom, "Custom axis");
                if *custom {
                    ui.label("Pivot point:");
                    ui.horizontal(|ui| {
                        ui.label("px:");
                        ui.add(egui::DragValue::new(px).speed(0.1).range(-1e6..=1e6));
                        ui.label("py:");
                        ui.add(egui::DragValue::new(py).speed(0.1).range(-1e6..=1e6));
                        ui.label("pz:");
                        ui.add(egui::DragValue::new(pz).speed(0.1).range(-1e6..=1e6));
                    });
                    ui.label("Axis direction:");
                    ui.horizontal(|ui| {
                        ui.label("ax:");
                        ui.add(egui::DragValue::new(ax).speed(0.1).range(-1e6..=1e6));
                        ui.label("ay:");
                        ui.add(egui::DragValue::new(ay).speed(0.1).range(-1e6..=1e6));
                        ui.label("az:");
                        ui.add(egui::DragValue::new(az).speed(0.1).range(-1e6..=1e6));
                    });
                } else {
                    ui.horizontal(|ui| {
                        ui.label("Axis:");
                        ui.radio_value(axis, crate::RotateAxis::X, "X");
                        ui.radio_value(axis, crate::RotateAxis::Y, "Y");
                        ui.radio_value(axis, crate::RotateAxis::Z, "Z");
                    });
                }
                ui.horizontal(|ui| {
                    ui.label("Angle (deg):");
                    ui.add(egui::DragValue::new(angle_deg).speed(1.0).range(-360.0..=360.0));
                });
                ui.horizontal(|ui| {
                    ui.label("Mode:");
                    ui.radio_value(mode, crate::MirrorMode::Copy, "Copy (keep originals)");
                    ui.radio_value(mode, crate::MirrorMode::InPlace, "In-place (move)");
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::Scale {
                sx,
                sy,
                sz,
                custom_center,
                cx,
                cy,
                cz,
            } => {
                ui.heading("Scale Selection");
                ui.add_space(4.0);
                ui.checkbox(custom_center, "Custom center");
                if *custom_center {
                    ui.label("Center point:");
                    ui.horizontal(|ui| {
                        ui.label("cx:");
                        ui.add(egui::DragValue::new(cx).speed(0.1).range(-1e6..=1e6));
                        ui.label("cy:");
                        ui.add(egui::DragValue::new(cy).speed(0.1).range(-1e6..=1e6));
                        ui.label("cz:");
                        ui.add(egui::DragValue::new(cz).speed(0.1).range(-1e6..=1e6));
                    });
                }
                ui.horizontal(|ui| {
                    ui.label("Sx:");
                    ui.add(egui::DragValue::new(sx).speed(0.1).range(0.01..=100.0));
                });
                ui.horizontal(|ui| {
                    ui.label("Sy:");
                    ui.add(egui::DragValue::new(sy).speed(0.1).range(0.01..=100.0));
                });
                ui.horizontal(|ui| {
                    ui.label("Sz:");
                    ui.add(egui::DragValue::new(sz).speed(0.1).range(0.01..=100.0));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::PolarArray { count, axis, total_deg } => {
                ui.heading("Polar Array");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Copies:");
                    ui.add(egui::DragValue::new(count).range(1..=1000));
                });
                ui.horizontal(|ui| {
                    ui.label("Axis:");
                    ui.radio_value(axis, crate::RotateAxis::X, "X");
                    ui.radio_value(axis, crate::RotateAxis::Y, "Y");
                    ui.radio_value(axis, crate::RotateAxis::Z, "Z");
                });
                ui.horizontal(|ui| {
                    ui.label("Total angle (deg):");
                    ui.add(egui::DragValue::new(total_deg).speed(1.0).range(-360.0..=360.0));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::Divide { n } => {
                ui.heading("Divide Member");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Segments:");
                    ui.add(egui::DragValue::new(n).range(2..=1000));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::Merge { tolerance } => {
                ui.heading("Merge Coincident Nodes");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Tolerance (m):");
                    ui.add(egui::DragValue::new(tolerance).speed(0.001).range(0.0..=1.0));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::SaveSelection { name } => {
                ui.heading("Save Selection as Group");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Name:");
                    ui.text_edit_singleline(name);
                });
                ui.add_space(4.0);
                if ui.button("Save").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::Renumber { axis } => {
                ui.heading("Renumber Nodes");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Sort by:");
                    ui.radio_value(axis, crate::RenumberAxis::X, "X");
                    ui.radio_value(axis, crate::RenumberAxis::Y, "Y");
                    ui.radio_value(axis, crate::RenumberAxis::Z, "Z");
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::Align { axis, value } => {
                ui.heading("Align Nodes to Plane");
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label("Plane normal:");
                    ui.radio_value(axis, crate::AlignAxis::X, "X");
                    ui.radio_value(axis, crate::AlignAxis::Y, "Y");
                    ui.radio_value(axis, crate::AlignAxis::Z, "Z");
                });
                ui.horizontal(|ui| {
                    ui.label("Coordinate value:");
                    ui.add(egui::DragValue::new(value).speed(0.1).range(-1e6..=1e6));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::ConvertElement { kind } => {
                ui.heading("Convert Element Type");
                ui.add_space(4.0);
                for &k in crate::ElementKind::ALL.iter() {
                    ui.radio_value(kind, k, k.label());
                }
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::LineMesh {
                x0,
                y0,
                z0,
                x1,
                y1,
                z1,
                n,
            } => {
                ui.heading("Generate Line Mesh");
                ui.add_space(4.0);
                ui.label("Start point:");
                ui.horizontal(|ui| {
                    ui.label("x0:");
                    ui.add(egui::DragValue::new(x0).speed(0.1).range(-1e6..=1e6));
                    ui.label("y0:");
                    ui.add(egui::DragValue::new(y0).speed(0.1).range(-1e6..=1e6));
                    ui.label("z0:");
                    ui.add(egui::DragValue::new(z0).speed(0.1).range(-1e6..=1e6));
                });
                ui.label("End point:");
                ui.horizontal(|ui| {
                    ui.label("x1:");
                    ui.add(egui::DragValue::new(x1).speed(0.1).range(-1e6..=1e6));
                    ui.label("y1:");
                    ui.add(egui::DragValue::new(y1).speed(0.1).range(-1e6..=1e6));
                    ui.label("z1:");
                    ui.add(egui::DragValue::new(z1).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("Segments:");
                    ui.add(egui::DragValue::new(n).range(1..=10000));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::GridMesh {
                x0,
                y0,
                z0,
                dx,
                dy,
                nx,
                ny,
            } => {
                ui.heading("Generate Grid Mesh");
                ui.add_space(4.0);
                ui.label("Origin corner:");
                ui.horizontal(|ui| {
                    ui.label("x0:");
                    ui.add(egui::DragValue::new(x0).speed(0.1).range(-1e6..=1e6));
                    ui.label("y0:");
                    ui.add(egui::DragValue::new(y0).speed(0.1).range(-1e6..=1e6));
                    ui.label("z0:");
                    ui.add(egui::DragValue::new(z0).speed(0.1).range(-1e6..=1e6));
                });
                ui.label("Extent:");
                ui.horizontal(|ui| {
                    ui.label("dx:");
                    ui.add(egui::DragValue::new(dx).speed(0.1).range(-1e6..=1e6));
                    ui.label("dy:");
                    ui.add(egui::DragValue::new(dy).speed(0.1).range(-1e6..=1e6));
                });
                ui.label("Divisions:");
                ui.horizontal(|ui| {
                    ui.label("nx:");
                    ui.add(egui::DragValue::new(nx).range(1..=1000));
                    ui.label("ny:");
                    ui.add(egui::DragValue::new(ny).range(1..=1000));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
            crate::TransformDialog::ArcMesh {
                cx,
                cy,
                cz,
                radius,
                start_deg,
                end_deg,
                n,
            } => {
                ui.heading("Generate Arc Mesh");
                ui.add_space(4.0);
                ui.label("Centre:");
                ui.horizontal(|ui| {
                    ui.label("cx:");
                    ui.add(egui::DragValue::new(cx).speed(0.1).range(-1e6..=1e6));
                    ui.label("cy:");
                    ui.add(egui::DragValue::new(cy).speed(0.1).range(-1e6..=1e6));
                    ui.label("cz:");
                    ui.add(egui::DragValue::new(cz).speed(0.1).range(-1e6..=1e6));
                });
                ui.horizontal(|ui| {
                    ui.label("Radius:");
                    ui.add(egui::DragValue::new(radius).speed(0.1).range(0.001..=1e6));
                });
                ui.label("Sweep (degrees):");
                ui.horizontal(|ui| {
                    ui.label("start:");
                    ui.add(egui::DragValue::new(start_deg).speed(1.0).range(-360.0..=360.0));
                    ui.label("end:");
                    ui.add(egui::DragValue::new(end_deg).speed(1.0).range(-360.0..=360.0));
                });
                ui.horizontal(|ui| {
                    ui.label("Segments:");
                    ui.add(egui::DragValue::new(n).range(1..=10000));
                });
                ui.add_space(4.0);
                if ui.button("Apply").clicked() {
                    apply = true;
                }
            }
        });
    if apply {
        match &dialog {
            crate::TransformDialog::Translate { dx, dy, dz } => {
                app.translate_selection(*dx, *dy, *dz);
            }
            crate::TransformDialog::Mirror {
                axis,
                mode,
                custom,
                px,
                py,
                pz,
                nx,
                ny,
                nz,
            } => {
                let (normal, point) = if *custom {
                    ([*nx, *ny, *nz], [*px, *py, *pz])
                } else {
                    let n = match axis {
                        crate::MirrorAxis::Yz => [1.0, 0.0, 0.0],
                        crate::MirrorAxis::Xz => [0.0, 1.0, 0.0],
                        crate::MirrorAxis::Xy => [0.0, 0.0, 1.0],
                    };
                    (n, [0.0, 0.0, 0.0])
                };
                app.mirror_selection(point, normal, *mode);
            }
            crate::TransformDialog::Array { count, dx, dy, dz } => {
                app.array_linear(*count, *dx, *dy, *dz);
            }
            crate::TransformDialog::Rotate {
                axis,
                angle_deg,
                mode,
                custom,
                px,
                py,
                pz,
                ax,
                ay,
                az,
            } => {
                let copy = *mode == crate::MirrorMode::Copy;
                if *custom {
                    app.rotate_selection_about([*ax, *ay, *az], [*px, *py, *pz], *angle_deg, copy);
                } else {
                    let ax_idx = match axis {
                        crate::RotateAxis::X => 0,
                        crate::RotateAxis::Y => 1,
                        crate::RotateAxis::Z => 2,
                    };
                    app.rotate_selection(ax_idx, *angle_deg, copy);
                }
            }
            crate::TransformDialog::Scale {
                sx,
                sy,
                sz,
                custom_center,
                cx,
                cy,
                cz,
            } => {
                if *custom_center {
                    app.scale_selection_about([*cx, *cy, *cz], *sx, *sy, *sz);
                } else {
                    app.scale_selection(*sx, *sy, *sz);
                }
            }
            crate::TransformDialog::PolarArray { count, axis, total_deg } => {
                let ax = match axis {
                    crate::RotateAxis::X => 0,
                    crate::RotateAxis::Y => 1,
                    crate::RotateAxis::Z => 2,
                };
                app.polar_array(*count, ax, *total_deg);
            }
            crate::TransformDialog::Divide { n } => {
                app.divide_member(*n);
            }
            crate::TransformDialog::Merge { tolerance } => {
                app.merge_coincident_nodes(*tolerance);
            }
            crate::TransformDialog::SaveSelection { name } => {
                app.save_named_selection(name.clone());
            }
            crate::TransformDialog::Renumber { axis } => {
                let ax = match axis {
                    crate::RenumberAxis::X => 0,
                    crate::RenumberAxis::Y => 1,
                    crate::RenumberAxis::Z => 2,
                };
                app.renumber_nodes(ax);
            }
            crate::TransformDialog::Align { axis, value } => {
                let ax = match axis {
                    crate::AlignAxis::X => 0,
                    crate::AlignAxis::Y => 1,
                    crate::AlignAxis::Z => 2,
                };
                app.align_nodes(ax, *value);
            }
            crate::TransformDialog::ConvertElement { kind } => {
                let releases = kind.releases();
                let label = kind.label();
                app.convert_element_type(releases, label);
            }
            crate::TransformDialog::LineMesh {
                x0,
                y0,
                z0,
                x1,
                y1,
                z1,
                n,
            } => {
                app.apply_line_mesh(*x0, *y0, *z0, *x1, *y1, *z1, *n);
            }
            crate::TransformDialog::GridMesh {
                x0,
                y0,
                z0,
                dx,
                dy,
                nx,
                ny,
            } => {
                app.apply_grid_mesh(*x0, *y0, *z0, *dx, *dy, *nx, *ny);
            }
            crate::TransformDialog::ArcMesh {
                cx,
                cy,
                cz,
                radius,
                start_deg,
                end_deg,
                n,
            } => {
                app.apply_arc_mesh(*cx, *cy, *cz, *radius, *start_deg, *end_deg, *n);
            }
        }
    } else if open {
        app.transform_dialog = Some(dialog);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The edge table is well formed: twelve distinct mid-edge views, each
    /// joining two cube corners that differ in exactly one coordinate.
    #[test]
    fn cube_edge_table_is_well_formed() {
        assert_eq!(CUBE_EDGES.len(), 12);
        let mut views: Vec<StandardView> = Vec::new();
        for e in &CUBE_EDGES {
            assert!(e.a < 8 && e.b < 8, "corner index out of range");
            let a = cube_corner(e.a);
            let b = cube_corner(e.b);
            let diffs = (0..3).filter(|&k| (a[k] - b[k]).abs() > 1e-12).count();
            assert_eq!(diffs, 1, "corners {}–{} are not a cube edge", e.a, e.b);
            assert!(
                StandardView::EDGES.contains(&e.view),
                "{:?} is not a mid-edge view",
                e.view
            );
            assert!(!views.contains(&e.view), "duplicate edge view {:?}", e.view);
            views.push(e.view);
        }
        assert_eq!(views.len(), StandardView::EDGES.len());
    }

    /// Each edge's view direction matches the axes its corners share: the two
    /// fixed coordinates carry the view's signs, the varying one is zero.
    #[test]
    fn cube_edge_views_match_their_fixed_corner_axes() {
        for e in &CUBE_EDGES {
            let a = cube_corner(e.a);
            let b = cube_corner(e.b);
            let d = e.view.eye_dir();
            for k in 0..3 {
                if (a[k] - b[k]).abs() > 1e-12 {
                    assert!(
                        d[k].abs() < 1e-9,
                        "{:?}: varying axis {k} should be the zero axis",
                        e.view
                    );
                } else {
                    assert!(
                        d[k].abs() > 0.5,
                        "{:?}: fixed axis {k} should dominate",
                        e.view
                    );
                    assert_eq!(
                        d[k] > 0.0,
                        a[k] > 0.0,
                        "{:?}: sign mismatch on axis {k}",
                        e.view
                    );
                }
            }
        }
    }

    /// `cube_pick` resolves corner → edge → face in that priority order.
    #[test]
    fn cube_pick_prefers_corner_then_edge_then_face() {
        let corners: Vec<egui::Pos2> = (0..8)
            .map(|i| {
                let c = cube_corner(i);
                egui::pos2(50.0 + c[0] as f32 * 50.0, 50.0 + c[1] as f32 * 50.0)
            })
            .collect();
        let edge = StandardView::FrontTop;
        let edges = vec![(edge, egui::pos2(0.0, 50.0), egui::pos2(100.0, 50.0))];
        let face = StandardView::Front;
        let faces = vec![(
            face,
            [
                egui::pos2(0.0, 0.0),
                egui::pos2(100.0, 0.0),
                egui::pos2(100.0, 100.0),
                egui::pos2(0.0, 100.0),
            ],
        )];
        // Near a corner → Iso, even though the point is also inside the edge band.
        assert_eq!(
            cube_pick(egui::pos2(2.0, 2.0), &corners, &edges, &faces),
            Some(StandardView::Iso)
        );
        // On the mid-edge band → the edge view.
        assert_eq!(
            cube_pick(egui::pos2(50.0, 50.0), &corners, &edges, &faces),
            Some(edge)
        );
        // Face interior, away from corners and edges → the face view.
        assert_eq!(
            cube_pick(egui::pos2(50.0, 90.0), &corners, &edges, &faces),
            Some(face)
        );
        // Outside every zone → nothing.
        assert_eq!(
            cube_pick(egui::pos2(500.0, 500.0), &corners, &edges, &faces),
            None
        );
    }

    // ── Mouse binding table (Change 2) ──────────────────────────────────

    /// Modifiers with only the named keys held.
    fn mods(alt: bool, shift: bool, command: bool) -> egui::Modifiers {
        egui::Modifiers {
            alt,
            shift,
            command,
            ..Default::default()
        }
    }

    /// The full drag binding table: left = box select, middle = pan,
    /// Shift+middle = orbit, right = pan, Alt+left = section cut.
    #[test]
    fn drag_action_table() {
        use egui::PointerButton::{Middle, Primary, Secondary};
        let plain = mods(false, false, false);
        assert_eq!(drag_action(Primary, plain), Some(DragAction::BoxSelect));
        assert_eq!(drag_action(Middle, plain), Some(DragAction::Pan));
        assert_eq!(drag_action(Secondary, plain), Some(DragAction::Pan));

        // Alt+left is the section-cut slide, not box select.
        assert_eq!(
            drag_action(Primary, mods(true, false, false)),
            Some(DragAction::SectionCut)
        );
        // Shift+middle orbits; Shift+left stays a box select.
        assert_eq!(
            drag_action(Middle, mods(false, true, false)),
            Some(DragAction::Orbit)
        );
        assert_eq!(
            drag_action(Primary, mods(false, true, false)),
            Some(DragAction::BoxSelect)
        );
    }

    /// Ctrl / Cmd does not change which camera gesture a drag is (only whether
    /// a box select adds to the selection, handled separately).
    #[test]
    fn drag_action_ignores_command_modifier() {
        use egui::PointerButton::Primary;
        assert_eq!(
            drag_action(Primary, mods(false, false, true)),
            Some(DragAction::BoxSelect)
        );
    }

    /// Click-selection behaviour from the modifiers: plain = replace,
    /// Shift = toggle, Ctrl/Cmd = add.
    #[test]
    fn click_select_table() {
        assert_eq!(
            click_select(mods(false, false, false)),
            ClickSelect::Replace
        );
        assert_eq!(click_select(mods(false, true, false)), ClickSelect::Toggle);
        assert_eq!(click_select(mods(false, false, true)), ClickSelect::Add);
        // Shift wins when both are held (matches the click handler's order).
        assert_eq!(click_select(mods(false, true, true)), ClickSelect::Toggle);
    }

    // ── Four-view layout (P24) ──────────────────────────────────────────

    #[test]
    fn quadrant_presets_are_correct() {
        assert_eq!(quadrant_preset(0).0, "Iso");
        assert_eq!(quadrant_preset(0).1, StandardView::Iso);
        assert_eq!(quadrant_preset(1).0, "Front");
        assert_eq!(quadrant_preset(1).1, StandardView::Front);
        assert_eq!(quadrant_preset(2).0, "Top");
        assert_eq!(quadrant_preset(2).1, StandardView::Top);
        assert_eq!(quadrant_preset(3).0, "Right");
        assert_eq!(quadrant_preset(3).1, StandardView::Right);
    }

    #[test]
    fn quadrant_preset_view_angles_match() {
        for i in 0..4u8 {
            let (_, view) = quadrant_preset(i as usize);
            let (az, el) = view.angles();
            assert!(az.is_finite() && el.is_finite());
        }
    }

    // ── Hover tooltip (P30) ─────────────────────────────────────────────

    use viewport_poc::edit_model::{MemberId, NodeId};

    fn tip_model() -> EditModel {
        let mut m = EditModel::new();
        let _ = m.add_node(1.0, 2.0, 3.0).unwrap();
        let _ = m.add_node(5.0, 2.0, 3.0).unwrap();
        let _ = m.add_member(NodeId(0), NodeId(1)).unwrap();
        m
    }

    #[test]
    fn hover_tooltip_none_returns_none() {
        let model = tip_model();
        assert_eq!(hover_tooltip_text(&model, SelectionState::None), None);
    }

    #[test]
    fn hover_tooltip_node_shows_id_and_coords() {
        let model = tip_model();
        let tip = hover_tooltip_text(&model, SelectionState::Node(NodeId(0))).unwrap();
        assert!(tip.contains("N0"), "tooltip should contain node id: {tip}");
        assert!(tip.contains("1.000"), "tooltip should contain x coord: {tip}");
        assert!(tip.contains("2.000"), "tooltip should contain y coord: {tip}");
        assert!(tip.contains("3.000"), "tooltip should contain z coord: {tip}");
    }

    #[test]
    fn hover_tooltip_node_with_support() {
        let mut model = tip_model();
        model.set_support(NodeId(0), SupportSpec::fixed()).unwrap();
        let tip = hover_tooltip_text(&model, SelectionState::Node(NodeId(0))).unwrap();
        assert!(tip.contains("Support"), "tooltip should mention support: {tip}");
    }

    #[test]
    fn hover_tooltip_member_shows_length_and_section() {
        let model = tip_model();
        let tip = hover_tooltip_text(&model, SelectionState::Member(MemberId(0))).unwrap();
        assert!(tip.contains("M0"), "tooltip should contain member id: {tip}");
        assert!(tip.contains("4.000"), "tooltip should contain length: {tip}");
        assert!(tip.contains("A ="), "tooltip should contain area: {tip}");
        assert!(tip.contains("Iy ="), "tooltip should contain Iy: {tip}");
    }

    #[test]
    fn hover_tooltip_stale_node_returns_none() {
        let model = tip_model();
        assert_eq!(
            hover_tooltip_text(&model, SelectionState::Node(NodeId(99))),
            None,
        );
    }

    #[test]
    fn hover_tooltip_stale_member_returns_none() {
        let model = tip_model();
        assert_eq!(
            hover_tooltip_text(&model, SelectionState::Member(MemberId(99))),
            None,
        );
    }

    #[test]
    fn palette_hover_color_differs_from_selected() {
        let dark = ViewportPalette::dark();
        assert_ne!(dark.hover, dark.selected, "hover and selected must differ (dark)");
        let light = ViewportPalette::light();
        assert_ne!(light.hover, light.selected, "hover and selected must differ (light)");
    }

    // ── Measurement annotations (P31) ──────────────────────────────────

    #[test]
    fn measure_distance_computes_euclidean_distance() {
        let ann = MeasureAnnotation::distance([0.0, 0.0, 0.0], [3.0, 4.0, 0.0]);
        assert_eq!(ann.kind, MeasureKind::Distance);
        assert!((ann.value - 5.0).abs() < 1e-12, "3-4-5 triangle: got {}", ann.value);
        assert_eq!(ann.points.len(), 2);
    }

    #[test]
    fn measure_distance_3d() {
        let ann = MeasureAnnotation::distance([1.0, 2.0, 3.0], [4.0, 6.0, 3.0]);
        assert!((ann.value - 5.0).abs() < 1e-12, "got {}", ann.value);
    }

    #[test]
    fn measure_angle_right_angle() {
        let ann = MeasureAnnotation::angle([1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let ann = ann.expect("non-degenerate angle");
        assert_eq!(ann.kind, MeasureKind::Angle);
        assert!((ann.value - 90.0).abs() < 1e-9, "right angle: got {}", ann.value);
    }

    #[test]
    fn measure_angle_180_degrees() {
        let ann = MeasureAnnotation::angle([1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [-1.0, 0.0, 0.0]);
        let ann = ann.expect("non-degenerate angle");
        assert!((ann.value - 180.0).abs() < 1e-9, "straight angle: got {}", ann.value);
    }

    #[test]
    fn measure_angle_degenerate_returns_none() {
        assert_eq!(
            MeasureAnnotation::angle([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
            None,
            "zero-length arm should return None",
        );
    }

    #[test]
    fn measure_angle_3d() {
        let ann = MeasureAnnotation::angle([1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        let ann = ann.expect("non-degenerate angle");
        assert!((ann.value - 90.0).abs() < 1e-9, "3D right angle: got {}", ann.value);
    }

    // ── Snap detection (P33) ─────────────────────────────────────────────

    use viewport_poc::camera::StandardView;
    use viewport_poc::scene::ViewportScene;

    /// Build a scene with two nodes at (0,0,0) and (4,0,0) and one member.
    fn snap_scene() -> ViewportScene {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let _ = m.add_member(a, b).unwrap();
        ViewportScene::from_edit_model(&m)
    }

    /// Top-down camera centred on the origin.
    fn top_camera() -> Camera3D {
        let mut cam = Camera3D::default();
        cam.set_view(StandardView::Top);
        cam
    }

    #[test]
    fn find_snap_returns_none_when_all_disabled() {
        let scene = snap_scene();
        let cam = top_camera();
        let settings = SnapSettings {
            grid: false,
            node: false,
            midpoint: false,
        };
        assert_eq!(
            find_snap(&scene, &cam, [100.0, 100.0], [800.0, 600.0], settings, 15.0),
            None
        );
    }

    #[test]
    fn find_snap_finds_nearest_node() {
        let scene = snap_scene();
        let cam = top_camera();
        let (w, h) = (800.0, 600.0);
        // Project node 0 to screen, then search near it.
        let sp = cam.project([0.0, 0.0, 0.0], w, h).expect("node 0 projects");
        let mouse = [sp.x + 3.0, sp.y - 2.0]; // within 15 px
        let snap = find_snap(
            &scene,
            &cam,
            mouse,
            [w, h],
            SnapSettings {
                grid: false,
                node: true,
                midpoint: false,
            },
            15.0,
        )
        .expect("should snap to node 0");
        assert_eq!(snap.kind, SnapKind::Node);
        assert_eq!(snap.node_id, Some(NodeId(0)));
        assert!((snap.position[0]).abs() < 1e-12);
        assert!((snap.position[2]).abs() < 1e-12);
    }

    #[test]
    fn find_snap_finds_midpoint() {
        let scene = snap_scene();
        let cam = top_camera();
        let (w, h) = (800.0, 600.0);
        // Member midpoint is at (2, 0, 0).
        let sp = cam.project([2.0, 0.0, 0.0], w, h).expect("midpoint projects");
        let mouse = [sp.x + 4.0, sp.y + 1.0];
        let snap = find_snap(
            &scene,
            &cam,
            mouse,
            [w, h],
            SnapSettings {
                grid: false,
                node: false,
                midpoint: true,
            },
            15.0,
        )
        .expect("should snap to midpoint");
        assert_eq!(snap.kind, SnapKind::Midpoint);
        assert!((snap.position[0] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn find_snap_finds_grid_intersection() {
        let scene = snap_scene();
        let cam = top_camera();
        let (w, h) = (800.0, 600.0);
        // Grid point (1, 0, 1) — not a node or midpoint.
        let sp = cam.project([1.0, 0.0, 1.0], w, h).expect("grid point projects");
        let mouse = [sp.x + 2.0, sp.y - 1.0];
        let snap = find_snap(
            &scene,
            &cam,
            mouse,
            [w, h],
            SnapSettings {
                grid: true,
                node: false,
                midpoint: false,
            },
            15.0,
        )
        .expect("should snap to grid");
        assert_eq!(snap.kind, SnapKind::Grid);
        assert!((snap.position[0] - 1.0).abs() < 1e-12);
        assert!((snap.position[2] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn find_snap_returns_closest_candidate() {
        let scene = snap_scene();
        let cam = top_camera();
        let (w, h) = (800.0, 600.0);
        // Node 0 is at (0,0,0), grid (0,0,0) coincides.  Search exactly at
        // the projected position — both are at distance 0, node wins by
        // insertion order (checked first).
        let sp = cam.project([0.0, 0.0, 0.0], w, h).expect("projects");
        let snap = find_snap(
            &scene,
            &cam,
            [sp.x, sp.y],
            [w, h],
            SnapSettings::all(),
            15.0,
        )
        .expect("should snap");
        // Node is checked before grid, so at equal distance node wins.
        assert_eq!(snap.kind, SnapKind::Node);
    }

    #[test]
    fn find_snap_returns_none_when_too_far() {
        let scene = snap_scene();
        let cam = top_camera();
        let (w, h) = (800.0, 600.0);
        // Search at a position far from any snap target.
        let sp = cam.project([50.0, 0.0, 50.0], w, h).expect("projects");
        let snap = find_snap(
            &scene,
            &cam,
            [sp.x, sp.y],
            [w, h],
            SnapSettings::all(),
            15.0,
        );
        // Grid snap at (50,0,50) is exactly at the cursor, so it should be
        // found.  Instead search at a non-grid position.
        let sp2 = cam.project([50.5, 0.0, 50.3], w, h).expect("projects");
        let snap2 = find_snap(
            &scene,
            &cam,
            [sp2.x, sp2.y],
            [w, h],
            SnapSettings {
                grid: false,
                node: true,
                midpoint: true,
            },
            15.0,
        );
        assert!(snap2.is_none(), "no node/midpoint within 15 px of (50.5, 50.3)");
        // `snap` should be Some (grid at 50,50 is within threshold).
        assert!(snap.is_some());
    }
}
