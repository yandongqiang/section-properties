//! Central 3D viewport canvas: geometry, loads, supports, and result
//! overlays.
//!
//! This is a straight move of the former `update()` central-panel body —
//! the drawing order and colors are unchanged.

use eframe::egui_glow;
use egui;
use structural_analysis::Dof3D;

use viewport_poc::app_state::AppMessage;
use viewport_poc::camera::{Camera3D, ScreenPos, StandardView};
use viewport_poc::display::{
    ResultViewMode, SectionCut, displacement_magnitudes, fmt_eng, max_abs, normalize,
};
use viewport_poc::edit_model::{MemberPointLoad3D, SupportSpec};
use viewport_poc::project;
use viewport_poc::scene::ViewportScene;
use viewport_poc::selection::{CombineMode, ScreenRect, ScreenRegion, SelectionState};
use viewport_poc::units::Quantity;

use super::dock::DockableWindow;
use super::gl_renderer::{self, RenderMode};
use super::module::WorkModule;
use super::nx::p2::unit_drag;
use super::theme::{TextPalette, ViewportPalette};
use crate::{BoundaryPopup, ViewportApp};
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Samples per member for the deformed-shape curve.
const DEFORM_SAMPLES: usize = 12;

/// Side length of the view-cube gizmo (points).
const VIEW_CUBE_SIZE: f32 = 90.0;
/// Screen-corner global-axes triad (view-options round): size in physical
/// pixels (× pixels-per-point in points), bottom-left, like Civil NX.
const CORNER_TRIAD_SIZE_PX: f32 = 62.0;
/// Height (points) of the view-tab strip.
const VIEW_TAB_HEIGHT: f32 = 26.0;
/// Margin between the view cube and the viewport corner (points).
const VIEW_CUBE_MARGIN: f32 = 12.0;
/// Click radius (points) around a projected cube corner that snaps to `Iso`.
const CUBE_CORNER_SNAP_PX: f32 = 7.0;
/// Click band (points) around a visible cube edge that snaps to the edge's
/// 45° two-axis view (Phase P7-2).
const CUBE_EDGE_SNAP_PX: f32 = 8.0;

/// On-screen mouse-binding reminder drawn over the viewport, generated
/// from the G3 shortcut binding table (`ui::shortcuts`) in the current
/// language — no hand-written constant to drift from the handlers.
fn help_bindings() -> String {
    super::shortcuts::help_line()
}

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
    /// Ctrl/Cmd+Shift+click removes the clicked entity (same modifiers as
    /// a subtracting box / polygon).
    Remove,
}

/// Resolve the click-selection behaviour from the modifier keys (pure).
fn click_select(mods: egui::Modifiers) -> ClickSelect {
    if mods.shift && mods.command {
        ClickSelect::Remove
    } else if mods.shift {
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
/// The viewport's GPU frame geometry through the geometry cache: the scene
/// mesh and selection overlay are rebuilt only when their inputs changed;
/// camera-only changes reuse both.
pub(crate) fn frame_geometry(
    cache: &mut gl_renderer::GeomCache,
    app: &ViewportApp,
    scene: &viewport_poc::scene::ViewportScene,
    aspect: f64,
    pixels_per_point: f32,
    pal: ViewportPalette,
) -> gl_renderer::GlGeometry {
    let show_base = app.display.mode != ResultViewMode::Deformed || app.display.show_undeformed;
    let inputs = gl_renderer::GeomInputs {
        scene,
        scene_gen: app.scene_gen,
        display: &app.display,
        selected: &app.selected,
        result: app.analysis_result(),
        // Animation frames mutate the override result in place; fold the
        // frame generation in so the mesh rebuilds per frame.
        result_gen: app
            .project
            .result_gen()
            .wrapping_add(app.capture.frame_gen.wrapping_mul(0x9e37_79b9_7f4a_7c15)),
        show_base,
        pixels_per_point,
        pal,
        quality: viewport_poc::display::quality(),
        plates: &app.plate_scene,
        plate_display: app.plate_display,
        solids: &app.solid_scene,
        solid_display: app.solid_display,
        legend_disp: app.legend_for(viewport_poc::result_view::LEGEND_DISPLACEMENT),
        legend_plate: app
            .plate_display
            .contour
            .map(|c| app.legend_for(&super::nx::results_view::plate_key(c)))
            .unwrap_or_default(),
        legend_solid: app
            .solid_display
            .contour
            .map(|c| app.legend_for(&super::nx::results_view::solid_key(c)))
            .unwrap_or_default(),
        // PP4a diff cloud field injection.
        custom_field: app
            .compare_custom_field()
            .or_else(|| app.soil_custom_field()),
    };
    cache.geometry(&inputs, &app.camera, aspect)
}

/// `N<id>` / `M<id>` label strings of a scene, rebuilt only when the scene
/// generation changes (polish round, item 4).
struct IdLabels {
    scene_gen: u64,
    n_nodes: usize,
    n_members: usize,
    nodes: Vec<std::sync::Arc<str>>,
    members: Vec<std::sync::Arc<str>>,
}

fn id_label_strings(scene_gen: u64, scene: &ViewportScene) -> std::rc::Rc<IdLabels> {
    thread_local! {
        static IDS: std::cell::RefCell<Option<std::rc::Rc<IdLabels>>> = const { std::cell::RefCell::new(None) };
    }
    IDS.with(|c| {
        let mut c = c.borrow_mut();
        if let Some(l) = c.as_ref()
            && l.scene_gen == scene_gen
            && l.n_nodes == scene.node_ids.len()
            && l.n_members == scene.member_ids.len()
        {
            return l.clone();
        }
        let l = std::rc::Rc::new(IdLabels {
            scene_gen,
            n_nodes: scene.node_ids.len(),
            n_members: scene.member_ids.len(),
            nodes: scene
                .node_ids
                .iter()
                .map(|n| format!("N{}", n.0).into())
                .collect(),
            members: scene
                .member_ids
                .iter()
                .map(|m| format!("M{}", m.0).into())
                .collect(),
        });
        *c = Some(l.clone());
        l
    })
}

pub fn show_viewport(app: &mut ViewportApp, ui: &mut egui::Ui) {
    // Surface any one-shot GPU-renderer message (e.g. a runtime fallback).
    if let Some(msg) = gl_renderer::take_message() {
        app.messages.push(AppMessage::warning(msg));
    }

    // Theme-dependent viewport palette (Phase P7-2): the 3-D canvas follows
    // the light/dark toggle, re-read every frame so a theme switch is
    // immediate in both renderers.
    let pal = app.capture.palette(app.dark_mode);
    // Capture job running (tail round H): clean image — no gizmos, help
    // text or stage strip; legends only when included in the settings.
    let clean = app.capture.capturing();
    let hide_legend = app.capture.suppress_legend(&app.capture_settings());
    // Fine-grained probe laps (only when SP_FRAMETIME=1; no clock reads
    // otherwise).
    let mut tp = super::frametime::enabled().then(std::time::Instant::now);
    let mut lap = |name: &'static str| {
        if let Some(t) = tp.as_mut() {
            super::frametime::record(name, t.elapsed());
            *t = std::time::Instant::now();
        }
    };

    // P6: animated mode shapes — the deformation scale oscillates.
    {
        use viewport_poc::app_state::ActiveResult;
        let modal = matches!(
            app.project.active_result_kind(),
            ActiveResult::Mode | ActiveResult::Buckling
        );
        if modal && app.display.animate_modes && !app.capture.anim_active() {
            let t = ui.input(|i| i.time);
            app.display.mode_phase = (t * std::f64::consts::TAU / 1.6).sin();
            ui.ctx().request_repaint();
        } else {
            app.display.mode_phase = 1.0;
        }
    }

    // Owned clone of the context so the rest of this function can keep using
    // `ctx` (the body below was written against a `&egui::Context`).
    let ctx = ui.ctx().clone();

    {
        app.validate_selection();
        // Results round: inactive members of the shown construction stage
        // (key-checked; recomputed only when the stage / options change).
        app.sync_stage_display();
        // PP4a: keep the diff cache current (key-checked).
        if app.results_view.compare.is_some() {
            app.refresh_compare();
        }
        // B1a: keep the soil-pressure cache current (key-checked).
        if app.results_view.soil_cloud {
            app.refresh_soil();
        }
        // Refresh the model size the orthographic depth range uses (view
        // options round): edits change it without re-framing.
        if let Some(scene) = &app.scene {
            let (min, max) = scene.bounding_box();
            let diag = (max[0] - min[0])
                .hypot(max[1] - min[1])
                .hypot(max[2] - min[2]);
            if diag.is_finite() && diag > 0.0 {
                app.camera.depth_extent = diag;
            }
        }

        let (rect, response) =
            ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        let w = rect.width() as f64;
        let h = rect.height() as f64;
        if w < 10.0 || h < 10.0 {
            return;
        }

        painter.rect_filled(rect, 0.0, pal.bg);
        // Capture crop source (tail round H).
        app.capture.viewport = Some((rect, ctx.pixels_per_point()));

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
        // Snap & views round: point picking / Zoom Window own the left
        // button while active; the view history is fed here.
        let sv_was_modal = app.snapview.modal();
        super::nx::snapview::viewport_input(app, &ctx, &response, rect, gizmo_rect);
        // A click that ends a pick / zoom window must not also select.
        let sv_modal = sv_was_modal || app.snapview.modal();
        // M1 direct modeling owns the left button / Esc / Enter while
        // modeling mode is on (camera gestures untouched).
        let draw_modal = super::draw::viewport_input(app, &ctx, &response, rect, gizmo_rect);

        if response.drag_started_by(egui::PointerButton::Primary) {
            let over_gizmo = response
                .interact_pointer_pos()
                .is_some_and(|p| gizmo_rect.contains(p));
            // Only a plain (non-Alt) left drag is a box select.  The band
            // origin is the press origin, so the rubber band starts exactly
            // where the button went down (not where the drag was detected).
            let polygon_mode = app.select_ui.polygon.is_some() || sv_modal || draw_modal;
            app.box_select_start =
                if primary_action == Some(DragAction::BoxSelect) && !over_gizmo && !polygon_mode {
                    ctx.input(|i| i.pointer.press_origin())
                        .or_else(|| response.interact_pointer_pos())
                } else {
                    None
                };
        }
        if response.dragged_by(egui::PointerButton::Primary) {
            let over_gizmo = response
                .interact_pointer_pos()
                .is_some_and(|p| gizmo_rect.contains(p));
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
        if response.drag_stopped_by(egui::PointerButton::Primary)
            && let Some(start) = app.box_select_start.take()
        {
            app.box_live.set(None);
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
                    // selection, Ctrl+Shift ⇒ remove; a plain box
                    // select replaces it.
                    let m = ctx.input(|i| i.modifiers);
                    let t0 = std::time::Instant::now();
                    app.region_select_rule(
                        &ScreenRegion::Rect(sr),
                        [w, h],
                        CombineMode::from_modifiers(m.shift, m.command),
                        box_rule(app.view_prefs.crossing_by_direction, start.x, end.x),
                    );
                    log_select_time("box", t0);
                    app.quick_edit = None;
                    app.boundary_popup = None;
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
        if ctx.input(|i| i.key_pressed(egui::Key::R)) {
            app.camera.reset();
        }
        // While picking / zooming, the viewport's own click handling (select,
        // quick edit, context menu, Esc-clears-selection) is suspended; the
        // polygon branch below is unaffected (the modes are exclusive).
        let sv_block = sv_modal || app.snapview.modal() || draw_modal;
        // ── Polygon select mode (interaction & selection round) ──
        // While a polygon is being drawn, clicks add vertices instead of
        // picking; Esc cancels it before anything else.
        let polygon_mode = app.select_ui.polygon.is_some();
        if polygon_mode {
            let local = |p: egui::Pos2| {
                [
                    p.x as f64 - rect.min.x as f64,
                    p.y as f64 - rect.min.y as f64,
                ]
            };
            let m = ctx.input(|i| i.modifiers);
            let mode = CombineMode::from_modifiers(m.shift, m.command);
            let (esc, enter, back) = ctx.input(|i| {
                (
                    i.key_pressed(egui::Key::Escape),
                    i.key_pressed(egui::Key::Enter),
                    i.key_pressed(egui::Key::Backspace),
                )
            });
            let mut finish = enter || response.secondary_clicked() || response.double_clicked();
            if esc {
                app.select_ui.polygon = None;
            } else {
                if back && let Some(p) = app.select_ui.polygon.as_mut() {
                    p.pts.pop();
                }
                if response.clicked()
                    && !response.double_clicked()
                    && let Some(pos) = response.interact_pointer_pos()
                    && !gizmo_rect.contains(pos)
                    && let Some(p) = app.select_ui.polygon.as_mut()
                {
                    finish |= p.click(local(pos));
                }
                if finish {
                    let t0 = std::time::Instant::now();
                    app.finish_polygon([w, h], mode);
                    log_select_time("polygon", t0);
                }
            }
        }
        // Escape closes the quick-edit / boundary popups first; only clears the
        // selection when nothing else is open.
        if !polygon_mode
            && !sv_block
            && ctx.input(|i| i.key_pressed(egui::Key::Escape))
            && app.quick_edit.is_none()
            && app.boundary_popup.is_none()
        {
            app.clear_selection();
        }

        // Selection on click — does NOT trigger solve.  Clicks on the view cube
        // are handled by the gizmo, not by picking.  A click in the viewport
        // also dismisses the quick-edit popup ("click away to close").
        //
        // Phase P6 modifiers: plain = replace, Shift = toggle, Ctrl/Cmd = add.
        if !polygon_mode
            && !sv_block
            && response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            let t0 = std::time::Instant::now();
            let mut hit = pick_at(app, pos, rect, w, h);
            log_select_time("pick", t0);
            // G3 selection filter: a filtered-out entity click behaves
            // like clicking empty space (double-click quick-edit and the
            // context menu below stay unfiltered).
            if hit != SelectionState::None && !app.filter_allows(hit) {
                hit = SelectionState::None;
            }
            match click_select(mods) {
                ClickSelect::Toggle => app.select_toggle(hit),
                ClickSelect::Add => app.select_add(hit),
                ClickSelect::Remove => {
                    let mut set = app.selected.clone();
                    set.remove_state(hit);
                    app.set_selection(set);
                }
                ClickSelect::Replace => app.select_only(hit),
            }
            app.quick_edit = None;
            app.boundary_popup = None;
        }

        // Double-click opens the quick-edit popup for the entity under the
        // cursor (Ctrl is not needed; a plain double-click).
        if !polygon_mode
            && !sv_block
            && response.double_clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            let hit = pick_at(app, pos, rect, w, h);
            app.open_quick_edit(hit, pos);
        }

        // Remember what was under the cursor when the context menu opens, so
        // its items stay stable while the menu is up, then draw the menu.
        if !polygon_mode
            && !sv_block
            && response.secondary_clicked()
            && let Some(pos) = response.interact_pointer_pos()
        {
            let hit = pick_at(app, pos, rect, w, h);
            app.ctx_menu_target = hit;
        }
        let menu_target = app.ctx_menu_target;
        if !polygon_mode && !sv_block {
            response.context_menu(|ui| {
                viewport_context_menu(app, ui, menu_target);
            });
        }

        lap("vp_input");
        let Some(scene) = &app.scene else {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                viewport_poc::i18n::tr("No model loaded"),
                egui::FontId::proportional(16.0),
                pal.label,
            );
            if !clean {
                draw_help_text(&app.view_prefs, &help_bindings(), rect, &painter, pal);
                let prefs = app.view_prefs;
                draw_corner_triad(&prefs, &app.camera, rect, &painter, pal);
                show_view_cube(&prefs, &mut app.camera, ui, rect, &painter, pal);
                show_view_tabs(&prefs, &mut app.camera, None, ui, rect, &painter, pal);
            }
            app.draw_capture_title(rect, &painter);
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
        // PP1: downward shift of the displacement legend when a vertical
        // plate / solid legend already occupies the right side.
        let mut legend_stack = 0.0f32;

        if use_gpu {
            // The cache lives in the app; take it out for the build so the
            // inputs can borrow the rest of the app immutably.
            let mut cache = std::mem::take(&mut app.geom_cache);
            let geom = super::frametime::timed("geom_build", || {
                frame_geometry(&mut cache, app, scene, w / h, ctx.pixels_per_point(), pal)
            });
            app.geom_cache = cache;
            if gl_renderer::backend() == Some(gl_renderer::GpuBackend::Wgpu) {
                let ppp = ctx.pixels_per_point();
                painter.add(eframe::egui_wgpu::Callback::new_paint_callback(
                    rect,
                    super::wgpu_renderer::SceneCallback {
                        geom: std::sync::Arc::new(geom),
                        size_px: super::wgpu_renderer::size_px(rect, ppp),
                        msaa: viewport_poc::display::quality().msaa,
                        shade: gl_renderer::shading_enabled(),
                        quality: viewport_poc::display::quality(),
                        ppp,
                    },
                ));
            } else {
                let callback = egui_glow::CallbackFn::new(move |info, painter| {
                    gl_renderer::paint(painter, &info, &geom);
                });
                painter.add(egui::PaintCallback {
                    rect,
                    callback: std::sync::Arc::new(callback),
                });
            }
            // Legend after the 3-D paint callback so it is drawn on top.
            // PP1: vertical legends stack on the right (plate / solid
            // first, displacement below); contour lines + extrema markers
            // overlay the same nodal-averaged field the colours show.
            let pv = app.snapview.named.post_viz.sanitised();
            // PP4a diff cloud: legend (vertical right, symmetric ± by
            // default) + contour/extrema overlay + member segments;
            // replaces the plate / solid / displacement legends.
            let compare_active =
                app.results_view.compare_cloud && app.results_view.compare_cache.is_some();
            if compare_active {
                if let Some(cache) = &app.results_view.compare_cache {
                    let leg = app.legend_for(viewport_poc::model_compare::COMPARE_LEGEND_KEY);
                    let vals: Vec<f64> = if cache.field_values.is_empty() {
                        cache.member_values.iter().flatten().copied().collect()
                    } else {
                        cache.field_values.clone()
                    };
                    let (alo, ahi) = vals
                        .iter()
                        .filter(|x| x.is_finite())
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &x| {
                            (a.min(x), b.max(x))
                        });
                    if alo.is_finite() && ahi.is_finite() {
                        let (lo, hi) = leg.range(alo, ahi);
                        if !cache.field_values.is_empty() && !app.plate_scene.plates.is_empty() {
                            draw_field_overlay(
                                &painter,
                                rect,
                                &app.camera,
                                &cut,
                                &app.plate_scene.plates,
                                &scene.node_positions,
                                &cache.field_values,
                                lo,
                                hi,
                                &pv,
                                &|v| v,
                                pal,
                            );
                        }
                        if pv.extrema_markers && !cache.field_values.is_empty() {
                            draw_extrema(
                                &painter,
                                rect,
                                &app.camera,
                                &cut,
                                &scene.node_positions,
                                &cache.field_values,
                                &|v| v,
                                pal,
                            );
                        }
                        // Member-force governing segments.
                        for (mi, v) in cache.member_values.iter().enumerate() {
                            let (Some(v), Some(&(ni, nj))) = (v, scene.member_nodes.get(mi)) else {
                                continue;
                            };
                            let (Some(pa), Some(pb)) = (
                                app.camera.project(scene.node_positions[ni], w, h),
                                app.camera.project(scene.node_positions[nj], w, h),
                            ) else {
                                continue;
                            };
                            let col = match leg.colour_t(*v, lo, hi) {
                                Ok(t) => {
                                    let [r, g, b] = viewport_poc::display::contour_color(t);
                                    egui::Color32::from_rgb(r, g, b)
                                }
                                Err([r, g, b]) => egui::Color32::from_rgb(r, g, b),
                            };
                            painter.line_segment(
                                [scr(&pa, rect), scr(&pb, rect)],
                                egui::Stroke::new(4.0_f32, col),
                            );
                        }
                        if !hide_legend && hi > lo {
                            let ticks = leg.ticks(lo, hi);
                            draw_range_legend(
                                &painter,
                                rect,
                                &format!(
                                    "{} ({}){}",
                                    viewport_poc::i18n::trs(&cache.field_title),
                                    if app.results_view.compare_percent {
                                        "%"
                                    } else {
                                        "SI"
                                    },
                                    if leg.manual {
                                        format!(" {}", tr("(locked)"))
                                    } else {
                                        String::new()
                                    }
                                ),
                                lo,
                                hi,
                                &ticks,
                                &leg,
                                pal,
                            );
                            legend_stack = viewport_poc::result_view::legend_stack_offset(&leg);
                        }
                    }
                }
            } else if app.results_view.soil_cloud
                && app
                    .results_view
                    .soil_cache
                    .as_ref()
                    .is_some_and(|(_, v)| v.iter().any(|x| x.is_finite()))
            {
                // B1a soil-pressure cloud: vertical legend right,
                // lo pinned at min(0, lo), negative = tension /
                // lift-off; contour/extrema overlay on the same
                // nodal values (NaN nodes stay grey / uncoloured).
                let units = app.display_units();
                let q = viewport_poc::units::Quantity::Stress;
                let leg = app.legend_for(viewport_poc::surface_spring::SOIL_PRESSURE_LEGEND_KEY);
                if let Some((_, values)) = &app.results_view.soil_cache {
                    if let Some((alo, ahi)) =
                        viewport_poc::surface_spring::soil_pressure_range(values)
                    {
                        let (lo, hi) = leg.range(alo, ahi);
                        if !app.plate_scene.plates.is_empty() {
                            draw_field_overlay(
                                &painter,
                                rect,
                                &app.camera,
                                &cut,
                                &app.plate_scene.plates,
                                &scene.node_positions,
                                values,
                                lo,
                                hi,
                                &pv,
                                &|v| units.to_display(q, v),
                                pal,
                            );
                        }
                        if pv.extrema_markers {
                            draw_extrema(
                                &painter,
                                rect,
                                &app.camera,
                                &cut,
                                &scene.node_positions,
                                values,
                                &|v| units.to_display(q, v),
                                pal,
                            );
                        }
                        if !hide_legend && hi > lo {
                            let ticks: Vec<f64> = leg
                                .ticks(lo, hi)
                                .into_iter()
                                .map(|v| units.to_display(q, v))
                                .collect();
                            draw_range_legend(
                                &painter,
                                rect,
                                &format!(
                                    "{} ({}){}",
                                    tr(
                                        "Soil pressure (compression +; negative = tension / lift-off)"
                                    ),
                                    units.label(q),
                                    if leg.manual {
                                        format!(" {}", tr("(locked)"))
                                    } else {
                                        String::new()
                                    }
                                ),
                                units.to_display(q, lo),
                                units.to_display(q, hi),
                                &ticks,
                                &leg,
                                pal,
                            );
                            legend_stack = viewport_poc::result_view::legend_stack_offset(&leg);
                        }
                    }
                }
            } else if let (Some(c), Some((lo, hi))) =
                (app.plate_display.contour, app.geom_cache.plate_range())
            {
                let units = app.display_units();
                let q = viewport_poc::display::shell_component_quantity(c);
                let leg = app.legend_for(&super::nx::results_view::plate_key(c));
                if let Some(r) = app.analysis_result() {
                    let values = structural_analysis::nodal_averaged_shell_results(r, c);
                    draw_field_overlay(
                        &painter,
                        rect,
                        &app.camera,
                        &cut,
                        &app.plate_scene.plates,
                        &scene.node_positions,
                        &values,
                        lo,
                        hi,
                        &pv,
                        &|v| units.to_display(q, v),
                        pal,
                    );
                }
                if !hide_legend {
                    let ticks: Vec<f64> = leg
                        .ticks(lo, hi)
                        .into_iter()
                        .map(|v| units.to_display(q, v))
                        .collect();
                    draw_range_legend(
                        &painter,
                        rect,
                        &format!(
                            "{} ({}){}",
                            viewport_poc::i18n::trs(viewport_poc::display::shell_component_label(
                                c
                            )),
                            units.label(q),
                            if leg.manual {
                                format!(" {}", tr("(locked)"))
                            } else {
                                String::new()
                            }
                        ),
                        units.to_display(q, lo),
                        units.to_display(q, hi),
                        &ticks,
                        &leg,
                        pal,
                    );
                    legend_stack = viewport_poc::result_view::legend_stack_offset(&leg);
                }
            } else if let (Some(c), Some((lo, hi))) =
                (app.solid_display.contour, app.geom_cache.solid_range())
            {
                // Solid contour legend (same slot as the plate legend;
                // the plate legend wins when both contours are on).
                let units = app.display_units();
                let q = viewport_poc::display::solid_component_quantity(c);
                let leg = app.legend_for(&super::nx::results_view::solid_key(c));
                if let Some(r) = app.analysis_result() {
                    let values = viewport_poc::hover::nodal_averaged_solid_values(
                        r,
                        c,
                        scene.node_positions.len(),
                    );
                    draw_field_overlay(
                        &painter,
                        rect,
                        &app.camera,
                        &cut,
                        &app.solid_scene.faces,
                        &scene.node_positions,
                        &values,
                        lo,
                        hi,
                        &pv,
                        &|v| units.to_display(q, v),
                        pal,
                    );
                }
                if !hide_legend {
                    let ticks: Vec<f64> = leg
                        .ticks(lo, hi)
                        .into_iter()
                        .map(|v| units.to_display(q, v))
                        .collect();
                    draw_range_legend(
                        &painter,
                        rect,
                        &format!(
                            "{} ({}){}",
                            viewport_poc::i18n::trs(viewport_poc::display::solid_component_label(
                                c
                            )),
                            units.label(q),
                            if leg.manual {
                                format!(" {}", tr("(locked)"))
                            } else {
                                String::new()
                            }
                        ),
                        units.to_display(q, lo),
                        units.to_display(q, hi),
                        &ticks,
                        &leg,
                        pal,
                    );
                    legend_stack = viewport_poc::result_view::legend_stack_offset(&leg);
                }
            }
            // PP1 probe path (beam axis / polyline) while its dialog is open.
            if app.results_view.probe_dialog && app.results_view.probe_path.len() >= 2 {
                let col = egui::Color32::from_rgb(255, 80, 200);
                let pts: Vec<egui::Pos2> = app
                    .results_view
                    .probe_path
                    .iter()
                    .filter_map(|p| app.camera.project(*p, w, h).map(|q| scr(&q, rect)))
                    .collect();
                for seg in pts.windows(2) {
                    painter.line_segment([seg[0], seg[1]], egui::Stroke::new(2.0_f32, col));
                }
                for p in &pts {
                    painter.circle_filled(*p, 3.5, col);
                }
            }
        } else if app.display.show_grid {
            // ── Draw grid (software) ── on the Z = 0 plan, the same lines as
            // the GPU grid (it was still drawn in the old Y-up X–Z plane).
            let gmin = -2.0;
            let gmax = 8.0;
            let step = 1.0;
            let mut i = gmin;
            while i <= gmax {
                if let (Some(a), Some(b)) = (
                    app.camera.project([gmin, -i, 0.0], w, h),
                    app.camera.project([gmax, -i, 0.0], w, h),
                ) {
                    painter.line_segment(
                        [scr(&a, rect), scr(&b, rect)],
                        egui::Stroke::new(1.0_f32, pal.grid),
                    );
                }
                if let (Some(a), Some(b)) = (
                    app.camera.project([i, -gmin, 0.0], w, h),
                    app.camera.project([i, -gmax, 0.0], w, h),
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
            let len = viewport_poc::display::origin_axis_length(app.camera.depth_extent);
            if use_gpu {
                draw_axis_labels(&app.camera, w, h, rect, &painter, len, pal);
            } else {
                draw_axes(&app.camera, w, h, rect, &painter, len, pal);
            }
        }
        {
            let prefs = app.view_prefs;
            draw_corner_triad(&prefs, &app.camera, rect, &painter, pal);
        }

        lap("vp_gpu");
        // ── Depth-sort members ──
        let order: Vec<usize> = (0..scene.n_members()).collect();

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
                let stage = app.display.stage_member_style(scene.member_ids[mi]);
                let (wd, col) = if is_sel {
                    (4.0, pal.selected)
                } else if let Some(st) = stage {
                    let wd = if st == viewport_poc::result_view::InactiveStyle::Wireframe {
                        1.0
                    } else {
                        2.5
                    };
                    (wd, egui::Color32::from_rgb(143, 148, 153))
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
            let node_q = viewport_poc::display::quality();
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
                if !is_sel && !node_q.show_nodes {
                    continue;
                }
                let r = if is_sel {
                    node_q.node_px * 0.8 + 1.0
                } else {
                    node_q.node_px * 0.5
                };
                let col = if is_sel { pal.selected } else { pal.node };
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
                    painter.rect_stroke(sq, 0.0, stroke, egui::StrokeKind::Inside);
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

        // ── Draw deformed shape (cubic Hermite beam curve) ──
        // Software only; in GPU mode the renderer sweeps the sampled curve as
        // depth-tested solids (see `GlGeometry::build`).
        if !use_gpu
            && app.display.mode == ResultViewMode::Deformed
            && let Some(result) = app.analysis_result()
        {
            let scale = app.display.effective_deformation_scale();
            let deformed = scene.deformed_positions(&result.displacements, scale);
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
                    let Some(pos) =
                        scene.member_deformed_point(mi, xi, &result.displacements, scale)
                    else {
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

        // ── Draw displacement color-coding ──
        // In GPU mode the member prisms are contoured by the renderer; only the
        // node markers (software) and the legend stay on the painter.
        if app.display.mode == ResultViewMode::Displacement
            && !(app.results_view.compare_cloud && app.results_view.compare_cache.is_some())
            && let Some(result) = app.analysis_result()
        {
            let mags = displacement_magnitudes(&result.displacements, scene.n_nodes());
            let max_mag = max_abs(&mags);
            let leg = app.legend_for(viewport_poc::result_view::LEGEND_DISPLACEMENT);
            let (lo, hi) = leg.range(0.0, max_mag);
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
                    let (t, [r, g, b]) = match leg.colour_t(mag, lo, hi) {
                        Ok(t) => (t, viewport_poc::display::contour_color(t)),
                        Err(c) => (normalize(mag, max_mag), c),
                    };
                    let col = egui::Color32::from_rgb(r, g, b);
                    let radius = (5.0 + t * 4.0) as f32;
                    painter.circle_filled(scr(&p, rect), radius, col);
                }
            }
            // PP1 extrema markers on the displacement field.
            {
                let pv = app.snapview.named.post_viz.sanitised();
                if pv.extrema_markers {
                    let units = app.display_units();
                    draw_extrema(
                        &painter,
                        rect,
                        &app.camera,
                        &cut,
                        &scene.node_positions,
                        &mags,
                        &|v| units.to_display(Quantity::Length, v),
                        pal,
                    );
                }
            }
            // Legend (render-quality step: active colour map, ticked
            // scale in display units).
            if !hide_legend && max_mag > 0.0 && hi > lo {
                let units = app
                    .project
                    .model
                    .as_ref()
                    .map(|m| m.settings().units)
                    .unwrap_or_default();
                let ticks: Vec<f64> = leg
                    .ticks(lo, hi)
                    .into_iter()
                    .map(|v| units.to_display(Quantity::Length, v))
                    .collect();
                draw_contour_legend(
                    &painter,
                    rect,
                    legend_stack,
                    &format!(
                        "{}{}",
                        trf!(
                            "Displacement |u| ({})",
                            "位移 |u|（{}）",
                            units.label(Quantity::Length)
                        ),
                        if leg.manual {
                            format!(" {}", tr("(locked)"))
                        } else {
                            String::new()
                        }
                    ),
                    units.to_display(Quantity::Length, lo),
                    units.to_display(Quantity::Length, hi),
                    units.to_display(Quantity::Length, max_mag),
                    &ticks,
                    &leg,
                    pal,
                );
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

        lap("vp_soft");
        // ── Internal-force diagrams (N / V / M) ──
        // Software: the full painter diagram (polylines, hatching, labels,
        // legend).  GPU: the 3-D depth-tested line strips are emitted by the
        // renderer, so only the numeric labels + legend stay on the painter.
        if use_gpu {
            super::diagrams::show_diagram_labels(app, scene, rect, &painter);
        } else {
            super::diagrams::show_diagrams(app, scene, rect, &painter);
        }

        lap("vp_diag_labels");
        // ── P7: traffic lanes, influence line, envelope, tracer ──
        super::nx::p7::draw_overlays(app, rect, &painter, w, h);
        lap("ov_p7");
        // ── P8: stage elements, tendon profiles ──
        super::nx::p8::draw_overlays(app, rect, &painter, w, h);
        lap("ov_p8");
        super::nx::p9::draw_overlays(app, rect, &painter, w, h);
        super::nx::steel::draw_overlays(app, rect, &painter, w, h);
        super::nx::concrete::draw_overlays(app, rect, &painter, w, h);
        super::nx::steel_intl::draw_overlays(app, rect, &painter, w, h);
        super::nx::timber::draw_overlays(app, rect, &painter, w, h);
        super::nx::seismic::draw_overlays(app, rect, &painter, w, h);
        super::nx::composite::draw_overlays(app, rect, &painter, w, h);
        super::nx::building::draw_overlays(app, rect, &painter, w, h);
        super::nx::bridgedesign::draw_overlays(app, rect, &painter, w, h);
        super::nx::connections::draw_overlays(app, rect, &painter, w, h);
        lap("ov_p9");
        super::nx::p10::draw_overlays(app, rect, &painter, w, h);

        lap("vp_nx_overlays");
        // ── Draw local axes for selected member (Software only; GPU triads) ──
        if !use_gpu
            && let (Some(mid), Some(result)) =
                (app.selected.primary().member_id(), app.analysis_result())
            && app.display.show_local_axes
            && !app.display.is_member_hidden(mid)
            && let Some(mi) = scene.member_index(mid)
            && let Ok((xh, yh, zh)) = result.member_local_axes(mi)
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

        // ── Node / element ID labels ──
        // Polish round, item 4: the ID strings are built once per scene
        // (shared `Arc<str>`, no per-frame `format!`), and anchors outside
        // the label reach are dropped before anything is queued.
        if app.display.show_node_labels || app.display.show_element_labels {
            let ids = id_label_strings(app.scene_gen, scene);
            let reach = painter.clip_rect().expand(super::labels::REACH);
            let font = egui::FontId::proportional(10.0);
            let proj = app.camera.projector(w, h);
            if app.display.show_node_labels {
                for (i, &pos) in scene.node_positions.iter().enumerate() {
                    if app.display.is_node_hidden(scene.node_ids[i]) || !cut.keeps(pos) {
                        continue;
                    }
                    let Some(p) = proj.project(pos) else {
                        continue;
                    };
                    let at = scr(&p, rect) + egui::vec2(8.0, 0.0);
                    if !reach.contains(at) {
                        continue;
                    }
                    super::labels::text(
                        &painter,
                        at,
                        egui::Align2::LEFT_CENTER,
                        ids.nodes[i].clone(),
                        font.clone(),
                        pal.label,
                        super::labels::PRIO_ID,
                    );
                }
            }
            // Civil NX Element Numbering.
            if app.display.show_element_labels {
                for (mi, &mid) in scene.member_ids.iter().enumerate() {
                    if app.display.is_member_hidden(mid) {
                        continue;
                    }
                    let (ni, nj) = scene.member_nodes[mi];
                    let mpos = viewport_poc::project::lerp(
                        scene.node_positions[ni],
                        scene.node_positions[nj],
                        0.5,
                    );
                    if !cut.keeps(mpos) {
                        continue;
                    }
                    let Some(p) = proj.project(mpos) else {
                        continue;
                    };
                    let at = scr(&p, rect) + egui::vec2(0.0, -8.0);
                    if !reach.contains(at) {
                        continue;
                    }
                    super::labels::text(
                        &painter,
                        at,
                        egui::Align2::CENTER_BOTTOM,
                        ids.members[mi].clone(),
                        font.clone(),
                        pal.label,
                        super::labels::PRIO_ID,
                    );
                }
            }
        }

        lap("vp_labels");
        // ── Label layer: plates + overlap avoidance (render quality) ──
        super::labels::flush(&painter, pal.legend_bg, pal.legend_border);

        lap("vp_label_flush");

        // ── View cube + view-tab strip (view-options round) ──
        // Borrowed out of `app` (scene is borrowed too): the gizmos only
        // need the camera + prefs.
        if !clean {
            let prefs = app.view_prefs;
            let bbox = scene.bounding_box();
            show_view_cube(&prefs, &mut app.camera, ui, rect, &painter, pal);
            show_view_tabs(&prefs, &mut app.camera, Some(bbox), ui, rect, &painter, pal);
        }

        // ── Help text ── (lifted above the corner triad when it is on)
        let help = super::draw::help_text(app)
            .or_else(|| super::nx::snapview::help_text(app))
            .unwrap_or_else(|| {
                if app.select_ui.polygon.is_some() {
                    super::shortcuts::polygon_help_line()
                } else {
                    help_bindings()
                }
            });
        let help_rect = if clean {
            egui::Rect::from_min_size(egui::pos2(rect.min.x, rect.max.y), egui::Vec2::ZERO)
        } else {
            draw_help_text(&app.view_prefs, &help, rect, &painter, pal)
        };

        // ── Polygon being drawn ──
        if let Some(poly) = &app.select_ui.polygon {
            draw_polygon_pick(&poly.pts, response.hover_pos(), rect, &painter, &pal);
        }

        // ── Box-select rubber band (drawn over the scene) ──
        if let Some(start) = app.box_select_start
            && response.dragged_by(egui::PointerButton::Primary)
            && let Some(cur) = response.interact_pointer_pos()
        {
            let band = egui::Rect::from_two_pos(start, cur);
            let crossing = box_rule(app.view_prefs.crossing_by_direction, start.x, cur.x)
                == structural_model::select::RegionRule::Crossing;
            if crossing {
                // Crossing (right-to-left): green dashed band, as in
                // CAD / Civil.
                let fill = egui::Color32::from_rgba_unmultiplied(60, 200, 90, 40);
                let stroke = egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(40, 170, 70));
                painter.rect_filled(band, 0.0, fill);
                let c = [
                    band.left_top(),
                    band.right_top(),
                    band.right_bottom(),
                    band.left_bottom(),
                    band.left_top(),
                ];
                painter.extend(egui::Shape::dashed_line(&c, stroke, 6.0, 4.0));
            } else {
                painter.rect_filled(band, 0.0, pal.band_fill);
                painter.rect_stroke(
                    band,
                    0.0,
                    egui::Stroke::new(1.0_f32, pal.band_stroke),
                    egui::StrokeKind::Inside,
                );
            }
            // G3: live mode label + throttled count (degrades to
            // label-only above the entity limit; count on release).
            draw_box_live_label(app, rect, band, crossing, &painter, pal);
        }
        // G3 demo band (screenshot hook only).
        if let Some(band) = app.demo_box_band {
            painter.rect_filled(band, 0.0, pal.band_fill);
            painter.rect_stroke(
                band,
                0.0,
                egui::Stroke::new(1.0_f32, pal.band_stroke),
                egui::StrokeKind::Inside,
            );
            draw_box_live_label(app, rect, band, false, &painter, pal);
        }
        // ── Snap marker / zoom-window rectangle (snap & views round) ──
        if !clean {
            super::nx::io::draw_underlays(app, rect, &painter, w, h);
            super::nx::snapview::viewport_overlay(app, &response, rect, &painter, &pal);
            // M1: work plane / rubber band / readout + modeling panel.
            super::draw::viewport_overlay(app, rect, &painter, &pal);
            // M2: ghost preview of array / mirror / transform copies.
            super::nx::p2::viewport_overlay(app, rect, &painter, &pal);
            // The modeling panel needs &mut app (scene is borrowed
            // here); main.rs draws it after the dock from the stored
            // viewport rect.
        }

        // ── Section-cut plane indicator (both renderers) ──
        draw_section_cut_plane(app, scene, rect, &painter, w, h, pal);

        // ── Construction-stage slider + hover values (results round) ──
        let strip = if clean {
            None
        } else {
            let right = help_right_limit(&app.view_prefs, rect, &painter);
            super::nx::results_view::stage_strip(app, ui, rect, help_rect.min.y, right)
        };
        super::nx::results_view::stage_keys(app, &ctx, response.hovered());
        {
            let over_overlay = response.hover_pos().is_some_and(|p| {
                gizmo_rect.contains(p)
                    || strip.is_some_and(|s| s.contains(p))
                    || (app.view_prefs.view_tabs
                        && view_tabs_rect(rect, view_tabs_width(&painter)).contains(p))
            });
            let blocked = clean
                || app.capture.anim_active()
                || over_overlay
                || sv_block
                || polygon_mode
                || app.draw.modeling
                || app.box_select_start.is_some()
                || app.quick_edit.is_some();
            super::nx::results_view::hover_tooltip(app, &ctx, &response, rect, blocked);
        }
        if !clean {
            draw_hover_highlight(app, rect, &painter, pal);
            draw_filter_indicator(app, ui, rect);
            set_viewport_cursor(
                app,
                &ctx,
                &response,
                polygon_mode || sv_block || app.draw.modeling,
            );
        }
        // Capture title block + animation transport overlay (round H).
        app.draw_capture_title(rect, &painter);
        super::nx::capture::anim_overlay(app, ui, rect);
    }
}

// ── Helpers ─────────────────────────────────────────────────────────────

/// Hover pre-selection highlight (GUI round G3): lightweight painter
/// overlay in the paler selection-family token — no scene rebuild, works
/// over both renderers.  The selected entity itself keeps the full
/// selection colour (hovering it draws nothing extra).
fn draw_hover_highlight(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    let target = app.hover_target;
    if target == SelectionState::None || app.selected.contains_state(target) {
        return;
    }
    let Some(scene) = &app.scene else { return };
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let proj = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let stroke = egui::Stroke::new(2.5_f32, pal.pre_selected);
    let outline = |idx: &[usize], painter: &egui::Painter| {
        let pts: Option<Vec<egui::Pos2>> = idx
            .iter()
            .map(|&n| scene.node_positions.get(n).copied().and_then(proj))
            .collect();
        if let Some(mut pts) = pts
            && pts.len() >= 2
        {
            pts.push(pts[0]);
            painter.add(egui::Shape::line(pts, stroke));
        }
    };
    match target {
        SelectionState::None => {}
        SelectionState::Node(id) => {
            if let Some(i) = scene.node_ids.iter().position(|n| *n == id)
                && let Some(p) = scene.node_positions.get(i).copied().and_then(proj)
            {
                painter.circle_stroke(p, 8.0, stroke);
            }
        }
        SelectionState::Member(id) => {
            if let Some(i) = scene.member_index(id)
                && let Some(&(ni, nj)) = scene.member_nodes.get(i)
            {
                outline(&[ni, nj], painter);
            }
        }
        SelectionState::Plate(id) => {
            if let Some(k) = app.plate_scene.ids.iter().position(|x| *x == id.0) {
                outline(&app.plate_scene.plates[k], painter);
            }
        }
        SelectionState::Solid(id) => {
            for (k, face) in app.solid_scene.faces.iter().enumerate() {
                if app.solid_scene.face_solid.get(k) == Some(&id.0) {
                    outline(face, painter);
                }
            }
        }
    }
}

/// Selection-type-filter indicator (GUI round G3): shown in the
/// viewport corner only while any type is off; clicking opens the
/// View Options dialog where the toggles live.
fn draw_filter_indicator(app: &mut ViewportApp, ui: &mut egui::Ui, rect: egui::Rect) {
    let f = app.sel_filter;
    if f.is_default() {
        return;
    }
    let mut off: Vec<&str> = Vec::new();
    if !f.nodes {
        off.push(tr("Nodes"));
    }
    if !f.members {
        off.push(tr("Members"));
    }
    if !f.plates {
        off.push(tr("Plates"));
    }
    if !f.solids {
        off.push(tr("Solids"));
    }
    let mut y = rect.min.y + 10.0;
    if app.capture.anim_active() {
        y += 44.0;
    }
    if app.plate_display.contour.is_some() {
        y += 76.0;
    }
    let label = trf!(
        "Selection filter: {} off",
        "选择过滤：{} 已关",
        off.join(", ")
    );
    let mut clicked = false;
    egui::Area::new(egui::Id::unique("nx_sel_filter_chip"))
        .fixed_pos(egui::pos2(rect.min.x + 10.0, y))
        .show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                clicked = ui
                    .button(label)
                    .on_hover_text(tr("Click to edit the selection type filter"))
                    .clicked();
            });
        });
    if clicked {
        app.view_options_open = true;
    }
}

/// Viewport cursor feedback (GUI round G3): drawing / box drag =
/// crosshair, pan / orbit drag = grabbing, hover over a pickable
/// entity = pointing hand, otherwise the default arrow.
fn set_viewport_cursor(
    app: &ViewportApp,
    ctx: &egui::Context,
    response: &egui::Response,
    drawing: bool,
) {
    if !response.hovered() && !response.dragged() {
        return;
    }
    let icon = if drawing || app.box_select_start.is_some() {
        egui::CursorIcon::Crosshair
    } else if response.dragged_by(egui::PointerButton::Middle)
        || response.dragged_by(egui::PointerButton::Secondary)
    {
        egui::CursorIcon::Grabbing
    } else if app.hover_target != SelectionState::None {
        egui::CursorIcon::PointingHand
    } else {
        egui::CursorIcon::Default
    };
    ctx.set_cursor_icon(icon);
}

/// Live box-select label (GUI round G3): window/crossing mode plus the
/// would-be-selected count, recomputed at most every ~80 ms; above
/// `box_live_limit` entities only the mode label shows (the count is
/// known on release, in the status bar).
fn draw_box_live_label(
    app: &ViewportApp,
    rect: egui::Rect,
    band: egui::Rect,
    crossing: bool,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    let total = app
        .scene
        .as_ref()
        .map(|sc| {
            sc.node_positions.len()
                + sc.member_nodes.len()
                + app.plate_scene.ids.len()
                + app.solid_scene.ids.len()
        })
        .unwrap_or(0);
    let mode = if crossing {
        tr("Crossing")
    } else {
        tr("Window")
    };
    let text = if total > app.view_prefs.box_live_limit as usize {
        mode.to_string()
    } else {
        let stale = app
            .box_live
            .get()
            .is_none_or(|(t, _)| t.elapsed() >= std::time::Duration::from_millis(80));
        if stale {
            let local = |p: egui::Pos2| {
                [
                    p.x as f64 - rect.min.x as f64,
                    p.y as f64 - rect.min.y as f64,
                ]
            };
            let sr = ScreenRect::from_corners(local(band.min), local(band.max));
            let rule = if crossing {
                structural_model::select::RegionRule::Crossing
            } else {
                structural_model::select::RegionRule::Window
            };
            let n = app
                .region_hits_rule(
                    &ScreenRegion::Rect(sr),
                    [rect.width() as f64, rect.height() as f64],
                    rule,
                )
                .len();
            app.box_live.set(Some((std::time::Instant::now(), n)));
        }
        let n = app.box_live.get().map(|(_, n)| n).unwrap_or(0);
        trf!("{} \u{b7} {} selected", "{} \u{b7} 将选 {} 个", mode, n)
    };
    let pos = egui::pos2(band.min.x, band.min.y - 6.0);
    let galley = painter.layout_no_wrap(text, egui::FontId::proportional(12.0), pal.label);
    let mut bg = egui::Rect::from_min_size(
        egui::pos2(pos.x - 4.0, pos.y - galley.size().y - 4.0),
        galley.size() + egui::vec2(8.0, 6.0),
    );
    if bg.min.y < rect.min.y + 2.0 {
        // Band touches the viewport top: label inside the band instead.
        bg = bg.translate(egui::vec2(0.0, band.min.y + 4.0 - bg.min.y));
    }
    painter.rect_filled(bg, 3.0, pal.legend_bg);
    painter.rect_stroke(
        bg,
        3.0,
        egui::Stroke::new(1.0_f32, pal.legend_border),
        egui::StrokeKind::Inside,
    );
    painter.galley(bg.min + egui::vec2(4.0, 3.0), galley, pal.label);
}

/// Box-select rule from the drag direction (snap & views round): with the
/// option on, a right-to-left drag is a **crossing** box (midas Civil:
/// “dragging from right to left also selects elements intersecting the
/// borders”), left-to-right a **window** box; with it off always window.
pub(crate) fn box_rule(
    by_direction: bool,
    start_x: f32,
    end_x: f32,
) -> structural_model::select::RegionRule {
    use structural_model::select::RegionRule;
    if by_direction && end_x < start_x {
        RegionRule::Crossing
    } else {
        RegionRule::Window
    }
}

/// `NX_SELECT_TIMING=1`: log the CPU time of a pick / box / polygon select
/// (interaction & selection round measurement hook; silent otherwise).
fn log_select_time(what: &str, t0: std::time::Instant) {
    if std::env::var_os("NX_SELECT_TIMING").is_some() {
        eprintln!(
            "SELECT-TIME {what} {:.3} ms",
            t0.elapsed().as_secs_f64() * 1e3
        );
    }
}

/// Draw the polygon being picked: filled translucent area, edges, a dashed
/// rubber edge to the pointer and vertex markers (first vertex larger —
/// clicking it closes the polygon).
fn draw_polygon_pick(
    pts: &[[f64; 2]],
    hover: Option<egui::Pos2>,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: &ViewportPalette,
) {
    let to = |p: &[f64; 2]| egui::pos2(rect.min.x + p[0] as f32, rect.min.y + p[1] as f32);
    let screen: Vec<egui::Pos2> = pts.iter().map(to).collect();
    let stroke = egui::Stroke::new(1.5_f32, pal.band_stroke);
    if screen.len() >= 3 {
        // egui fills convex shapes only; fan triangles approximate a concave
        // fill well enough for a translucent preview.
        let mut mesh = egui::Mesh::default();
        for p in &screen {
            mesh.colored_vertex(*p, pal.band_fill);
        }
        for k in 1..screen.len() as u32 - 1 {
            mesh.add_triangle(0, k, k + 1);
        }
        painter.add(egui::Shape::mesh(mesh));
    }
    for w in screen.windows(2) {
        painter.line_segment([w[0], w[1]], stroke);
    }
    if let (Some(last), Some(h)) = (screen.last(), hover.filter(|h| rect.contains(*h))) {
        painter.add(egui::Shape::dashed_line(&[*last, h], stroke, 5.0, 4.0));
        if screen.len() >= 2 {
            painter.add(egui::Shape::dashed_line(
                &[h, screen[0]],
                egui::Stroke::new(1.0_f32, pal.band_stroke),
                3.0,
                5.0,
            ));
        }
    }
    for (k, p) in screen.iter().enumerate() {
        let r = if k == 0 { 5.0 } else { 3.5 };
        painter.circle_filled(*p, r, pal.band_stroke);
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
    let reference = if n[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u = normalize3(cross3(n, reference));
    let v = cross3(n, u);
    (u, v)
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

/// Screen-corner global-axes triad (view-options round): fixed pixel size,
/// bottom-left, above the help text; rotates with the camera, drawn on top
/// (painter, so it works in the wgpu, glow and software paths).  X red, Y
/// green, Z blue, with letters.
fn draw_corner_triad(
    prefs: &viewport_poc::display::ViewPrefs,
    cam: &Camera3D,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    if !prefs.corner_triad {
        return;
    }
    let ppp = painter.ctx().pixels_per_point();
    let size = CORNER_TRIAD_SIZE_PX * ppp;
    let margin = 10.0 * ppp;
    let centre = egui::pos2(
        rect.min.x + margin + size * 0.5,
        rect.max.y - margin - size * 0.5,
    );
    let len = size * 0.38;
    let (_, right, up) = cam.basis();
    for (axis, col, lbl) in [
        ([1.0, 0.0, 0.0], pal.axis_x, "X"),
        ([0.0, 1.0, 0.0], pal.axis_y, "Y"),
        ([0.0, 0.0, 1.0], pal.axis_z, "Z"),
    ] {
        let sx = project::dot(axis, right);
        let sy = project::dot(axis, up);
        let end = egui::pos2(
            centre.x + (sx * len as f64) as f32,
            centre.y - (sy * len as f64) as f32,
        );
        painter.line_segment([centre, end], egui::Stroke::new(2.0 * ppp, col));
        painter.circle_filled(centre, 2.5 * ppp, pal.label);
        let lbl_len = len as f64 + 9.0 * ppp as f64;
        let lbl_pos = egui::pos2(
            centre.x + (sx * lbl_len) as f32,
            centre.y - (sy * lbl_len) as f32,
        );
        painter.text(
            lbl_pos,
            egui::Align2::CENTER_CENTER,
            lbl,
            egui::FontId::proportional(12.0 * ppp),
            col,
        );
    }
}

/// English tokens of the view tabs (translated by the table).
const VIEW_TAB_NAMES: [&str; 7] = ["Iso", "Front", "Back", "Left", "Right", "Top", "Bottom"];

/// Total width of the view-tab strip in the current language.
fn view_tabs_width(painter: &egui::Painter) -> f32 {
    let font = egui::FontId::proportional(12.0);
    let mut width = 4.0f32;
    for en in VIEW_TAB_NAMES {
        width += painter
            .layout_no_wrap(trs(en).to_string(), font.clone(), egui::Color32::WHITE)
            .size()
            .x
            + 14.0;
    }
    width
}

/// Right edge (x) the bottom-left help text may reach: left of the view
/// cube / view tabs when they are shown, minus a gap (UI-leftovers round:
/// the English line ran under the cube at 1280 px).
fn help_right_limit(
    prefs: &viewport_poc::display::ViewPrefs,
    rect: egui::Rect,
    painter: &egui::Painter,
) -> f32 {
    let mut right = rect.max.x - 10.0;
    if prefs.view_cube {
        right = right.min(view_cube_rect(rect).min.x - 12.0);
    }
    if prefs.view_tabs {
        let strip = view_tabs_rect(rect, view_tabs_width(painter));
        if rect.contains_rect(strip) {
            right = right.min(strip.min.x - 12.0);
        }
    }
    right
}

/// Draw the mouse-binding reminder bottom-left, wrapped to the width left of
/// the cube / tabs (at most two rows, then elided with "…") so it never runs
/// under the gizmos in any language or window width.
fn draw_help_text(
    prefs: &viewport_poc::display::ViewPrefs,
    text: &str,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) -> egui::Rect {
    let lift = if prefs.corner_triad {
        CORNER_TRIAD_SIZE_PX + 12.0
    } else {
        0.0
    };
    let left = rect.min.x + 10.0;
    let max_w = (help_right_limit(prefs, rect, painter) - left).max(40.0);
    let galley = painter.layout_job(help_layout_job(text, max_w, pal.help));
    let pos = egui::pos2(left, rect.max.y - 10.0 - lift - galley.size().y);
    let r = egui::Rect::from_min_size(pos, galley.size());
    painter.galley(pos, galley, pal.help);
    r
}

/// Layout job for the help text: wrap at `max_w`, two rows max, elide.
fn help_layout_job(text: &str, max_w: f32, color: egui::Color32) -> egui::text::LayoutJob {
    let mut job = egui::text::LayoutJob::single_section(
        text.to_owned(),
        egui::TextFormat::simple(egui::FontId::proportional(11.0), color),
    );
    job.wrap = egui::text::TextWrapping {
        max_width: max_w,
        max_rows: 2,
        break_anywhere: false,
        overflow_character: Some('…'),
    };
    job
}

/// Rect of the view-tab strip: right-aligned, one row above the cube.
fn view_tabs_rect(rect: egui::Rect, width: f32) -> egui::Rect {
    let cube = view_cube_rect(rect);
    egui::Rect::from_min_size(
        egui::pos2(cube.max.x - width, cube.min.y - VIEW_TAB_HEIGHT - 6.0),
        egui::vec2(width, VIEW_TAB_HEIGHT),
    )
}

/// Standard-view tab strip (view-options round): 轴测 Iso, 前 Front,
/// 后 Back, 左 Left, 右 Right, 顶 Top, 底 Bottom, in the language's own
/// short names.  The active tab is highlighted when the camera exactly
/// matches the preset; clicking a tab sets the view **and re-fits** the
/// model so it fills the view.
fn show_view_tabs(
    prefs: &viewport_poc::display::ViewPrefs,
    cam: &mut Camera3D,
    bbox: Option<([f64; 3], [f64; 3])>,
    ui: &mut egui::Ui,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    if !prefs.view_tabs {
        return;
    }
    // Short tab captions: English tokens translated by the table
    // ("Iso" → 轴测, "Front" → 前视, …).
    let names = VIEW_TAB_NAMES;
    let font = egui::FontId::proportional(12.0);
    let width = view_tabs_width(painter);
    let strip = view_tabs_rect(rect, width);
    if !rect.contains_rect(strip) {
        return;
    }
    let mut x = strip.min.x;
    for (i, en) in names.iter().enumerate() {
        let view = StandardView::ALL_SEVEN[i];
        let lbl = trs(*en);
        let tw = painter
            .layout_no_wrap(lbl.to_string(), font.clone(), pal.label)
            .size()
            .x
            + 14.0;
        let r =
            egui::Rect::from_min_size(egui::pos2(x, strip.min.y), egui::vec2(tw, strip.height()));
        let active = cam.is_view(view);
        painter.rect_filled(
            r,
            3.0,
            if active {
                pal.cube_face
            } else {
                pal.cube_panel
            },
        );
        painter.rect_stroke(
            r,
            3.0,
            egui::Stroke::new(1.0, pal.cube_border),
            egui::StrokeKind::Inside,
        );
        painter.text(
            r.center(),
            egui::Align2::CENTER_CENTER,
            lbl,
            font.clone(),
            if active { pal.cube_text } else { pal.label },
        );
        let resp = ui.interact(r, ui.scope_id().with(("view_tab", i)), egui::Sense::click());
        if resp.clicked() {
            cam.set_view(view);
            if let Some((min, max)) = bbox {
                cam.frame_tight(min, max, (rect.width() / rect.height()) as f64);
            }
        }
        resp.on_hover_text(trs(view.label()));
        x += tw;
    }
}

/// Right-click context menu, with items depending on `target`.
fn viewport_context_menu(app: &mut ViewportApp, ui: &mut egui::Ui, target: SelectionState) {
    // G3: zoom to selection (Shift+F), disabled with no selection.
    if ui
        .add_enabled(
            !app.selected.is_empty(),
            egui::Button::new(tr("Zoom to Selection")),
        )
        .clicked()
    {
        app.zoom_to_selection();
        ui.close();
    }
    ui.separator();
    match target {
        SelectionState::Node(id) => {
            ui.label(egui::RichText::new(trf!("Node N{}", "节点 N{}", id.0)).strong());
            ui.separator();
            let target = SelectionState::Node(id);
            let multi = app.selected.contains_state(target) && app.selected.len() > 1;
            let del_label = if multi {
                trf!(
                    "Delete selection ({})",
                    "删除选择（{}）",
                    app.selected.len()
                )
            } else {
                "Delete node".to_string()
            };
            if ui.button(trs(del_label)).clicked() {
                app.delete_target_or_selection(target);
                ui.close();
            }
            let hide_label = if multi { "Hide selection" } else { "Hide node" };
            if ui.button(trs(hide_label)).clicked() {
                app.hide_target_or_selection(target);
                ui.close();
            }
            if ui.button(tr("Hide others")).clicked() {
                app.select_only(target);
                app.hide_others_for_selection();
                ui.close();
            }
            if ui.button(tr("Show all")).clicked() {
                app.show_all_hidden();
                ui.close();
            }
            ui.separator();
            if ui.button(tr("Add support\u{2026}")).clicked() {
                app.select_and_open(SelectionState::Node(id), WorkModule::Model);
                ui.close();
            }
            if ui.button(tr("Add nodal load\u{2026}")).clicked() {
                app.select_and_open(SelectionState::Node(id), WorkModule::Load);
                ui.close();
            }
            super::nx::batch::context_menu_item(app, ui, target);
            ui.separator();
            if ui.button(tr("Zoom to node")).clicked() {
                app.zoom_to_node(id);
                ui.close();
            }
        }
        SelectionState::Member(id) => {
            ui.label(egui::RichText::new(trf!("Member M{}", "构件 M{}", id.0)).strong());
            ui.separator();
            let target = SelectionState::Member(id);
            let multi = app.selected.contains_state(target) && app.selected.len() > 1;
            let del_label = if multi {
                trf!(
                    "Delete selection ({})",
                    "删除选择（{}）",
                    app.selected.len()
                )
            } else {
                "Delete member".to_string()
            };
            if ui.button(trs(del_label)).clicked() {
                app.delete_target_or_selection(target);
                ui.close();
            }
            let hide_label = if multi {
                "Hide selection"
            } else {
                "Hide member"
            };
            if ui.button(trs(hide_label)).clicked() {
                app.hide_target_or_selection(target);
                ui.close();
            }
            if ui.button(tr("Hide others")).clicked() {
                app.select_only(target);
                app.hide_others_for_selection();
                ui.close();
            }
            if ui.button(tr("Show all")).clicked() {
                app.show_all_hidden();
                ui.close();
            }
            ui.separator();
            if ui.button(tr("Assign section\u{2026}")).clicked() {
                app.select_and_open(SelectionState::Member(id), WorkModule::Section);
                ui.close();
            }
            if ui.button(tr("Add member load\u{2026}")).clicked() {
                app.select_and_open(SelectionState::Member(id), WorkModule::Load);
                ui.close();
            }
            if ui.button(tr("Show end forces")).clicked() {
                app.show_member_end_forces(id);
                ui.close();
            }
            super::nx::batch::context_menu_item(app, ui, SelectionState::Member(id));
            ui.separator();
            if ui.button(tr("Zoom to member")).clicked() {
                app.zoom_to_member(id);
                ui.close();
            }
        }
        SelectionState::Plate(id) => super::nx::select::plate_context_menu(app, ui, id),
        SelectionState::Solid(id) => super::nx::select::solid_context_menu(app, ui, id),
        SelectionState::None => {
            if ui.button(tr("Fit")).clicked() {
                app.fit_view();
                ui.close();
            }
            if ui.button(tr("Show all")).clicked() {
                app.show_all_hidden();
                ui.close();
            }
            // Snap & views round: Zoom Window / Previous View / Named View.
            {
                use super::nx::snapview::SvCmd as Sv;
                for c in [Sv::ZoomWindow, Sv::PreviousView, Sv::NamedViews] {
                    if ui
                        .add_enabled(
                            app.sv_command_enabled(c).is_ok(),
                            egui::Button::new(viewport_poc::i18n::trs(c.label())),
                        )
                        .clicked()
                    {
                        app.execute_sv(c);
                        ui.close();
                    }
                }
            }
            ui.separator();
            let mut grid = app.display.show_grid;
            if ui.checkbox(&mut grid, tr("Ground grid")).changed() {
                app.display.show_grid = grid;
            }
            let mut labels = app.display.show_node_labels;
            if ui.checkbox(&mut labels, tr("Node labels")).changed() {
                app.display.show_node_labels = labels;
            }
            let mut axes = app.display.show_local_axes;
            if ui.checkbox(&mut axes, tr("Local axes")).changed() {
                app.display.show_local_axes = axes;
            }
            super::nx::batch::context_menu_item(app, ui, SelectionState::None);
            ui.separator();
            super::nx::select::selection_menu_items(app, ui);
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
    let c = [
        if i & 1 == 0 { -1.0 } else { 1.0 },
        if i & 2 == 0 { -1.0 } else { 1.0 },
        if i & 4 == 0 { -1.0 } else { 1.0 },
    ];
    cube_zup(c)
}

/// The cube tables are written in the former Y-up frame (`F` = +Z, `T` =
/// +Y); this rotation (x, y, z) → (x, −z, y) places them in the Z-up world:
/// Front faces −Y, Top faces +Z (Civil NX).  The camera presets use the same
/// rotation, so every face still snaps to its own view.
const fn cube_zup(v: [f64; 3]) -> [f64; 3] {
    [v[0], -v[2], v[1]]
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
    prefs: &viewport_poc::display::ViewPrefs,
    cam: &mut Camera3D,
    ui: &mut egui::Ui,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: ViewportPalette,
) {
    if !prefs.view_cube {
        return;
    }
    let region = view_cube_rect(rect);
    if !rect.contains_rect(region) {
        return;
    }

    painter.rect_filled(region, 4.0, pal.cube_panel);
    painter.rect_stroke(
        region,
        4.0,
        egui::Stroke::new(1.0_f32, pal.cube_border),
        egui::StrokeKind::Inside,
    );

    let (forward, right, up) = cam.basis();
    let eye_dir = [-forward[0], -forward[1], -forward[2]];
    let light = project::normalize([0.35, -0.45, 0.85]);
    let center = region.center();
    let scale = VIEW_CUBE_SIZE as f64 * 0.24;
    let project_dir = |w: [f64; 3]| -> egui::Pos2 {
        let x = project::dot(w, right);
        let y = project::dot(w, up);
        egui::pos2(center.x + (x * scale) as f32, center.y - (y * scale) as f32)
    };

    let mut face_polys: Vec<(StandardView, [egui::Pos2; 4])> = Vec::new();
    for face in &CUBE_FACES {
        let normal = cube_zup(face.normal);
        if project::dot(normal, eye_dir) <= 1e-6 {
            continue; // back-facing
        }
        let pts = [
            project_dir(cube_zup(face.corners[0])),
            project_dir(cube_zup(face.corners[1])),
            project_dir(cube_zup(face.corners[2])),
            project_dir(cube_zup(face.corners[3])),
        ];
        let lit = 0.45 + 0.55 * project::dot(normal, light).max(0.0);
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
        ui.scope_id().with("view_cube"),
        egui::Sense::click_and_drag(),
    );
    if response.dragged() {
        let d = response.drag_delta();
        cam.orbit(d.x as f64 * 0.02, d.y as f64 * 0.02);
    } else if response.clicked()
        && let Some(pos) = response.interact_pointer_pos()
        && let Some(view) = cube_pick(pos, &corners, &edge_segments, &face_polys)
    {
        cam.set_view(view);
    }
    // Hover names the snap target under the cursor.
    if response.hovered()
        && let Some(view) = response
            .interact_pointer_pos()
            .and_then(|pos| cube_pick(pos, &corners, &edge_segments, &face_polys))
    {
        response.on_hover_text(trf!(
            "{} view — click to snap",
            "{} 视图 — 单击吸附",
            viewport_poc::i18n::trs(view.label())
        ));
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
    let units = app.display_units();
    let coord_hint = format!(
        "{} ({})",
        app.display_settings().coord_mode.label(),
        units.label(Quantity::Length)
    );
    let target = qe.target;
    let mut open = true;
    let mut apply = false;
    let mut close = false;

    egui::Window::new(tr("Quick edit"))
        .id(egui::Id::unique("quick_edit_popup"))
        .collapsible(false)
        .resizable(false)
        .dockable(ctx, egui::Id::unique("quick_edit_popup"), tr("Quick edit"))
        .open(&mut open)
        .default_pos(qe.anchor + egui::vec2(14.0, 14.0))
        .show(ctx, |ui| {
            match target {
                SelectionState::Node(id) => {
                    ui.label(
                        egui::RichText::new(trf!(
                            "Node N{}  {coord_hint}",
                            "节点 N{}  {coord_hint}",
                            id.0
                        ))
                        .strong(),
                    );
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
                    ui.label(egui::RichText::new(trf!("Member M{}", "构件 M{}", id.0)).strong());
                    ui.horizontal(|ui| {
                        ui.label("N i:");
                        ui.add(egui::TextEdit::singleline(&mut qe.node_i).desired_width(48.0));
                        ui.label("N j:");
                        ui.add(egui::TextEdit::singleline(&mut qe.node_j).desired_width(48.0));
                    });
                    ui.separator();
                    ui.label(tr("Section / material:"));
                    egui::Grid::new("quick_section_grid")
                        .num_columns(2)
                        .spacing([8.0, 3.0])
                        .show(ui, |ui| {
                            ui.label("E:");
                            ui.add(
                                unit_drag(&mut app.member_edit.e, units, Quantity::Stress)
                                    .speed(1e8)
                                    .range(1.0..=1e12),
                            );
                            ui.end_row();
                            ui.label("G:");
                            ui.add(
                                unit_drag(&mut app.member_edit.g, units, Quantity::Stress)
                                    .speed(1e8)
                                    .range(1.0..=1e12),
                            );
                            ui.end_row();
                            ui.label("A:");
                            ui.add(
                                unit_drag(&mut app.member_edit.area, units, Quantity::Area)
                                    .speed(1e-5)
                                    .range(1e-12..=1.0),
                            );
                            ui.end_row();
                            ui.label(tr("Iy:"));
                            ui.add(
                                unit_drag(&mut app.member_edit.iy, units, Quantity::Inertia)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                            ui.label(tr("Iz:"));
                            ui.add(
                                unit_drag(&mut app.member_edit.iz, units, Quantity::Inertia)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                            ui.label("J:");
                            ui.add(
                                unit_drag(&mut app.member_edit.j, units, Quantity::Inertia)
                                    .speed(1e-8)
                                    .range(1e-15..=1.0),
                            );
                            ui.end_row();
                        });
                }
                SelectionState::Plate(_) | SelectionState::Solid(_) | SelectionState::None => {}
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button(tr("Apply")).clicked() {
                    apply = true;
                }
                if ui.button(tr("Close")).clicked() {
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

    let title = boundary_title(&pop);
    egui::Window::new(trs(&title))
        .id(egui::Id::unique("boundary_popup"))
        .collapsible(false)
        .resizable(false)
        .dockable(ctx, egui::Id::unique("boundary_popup"), trs(&title))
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
        BoundaryPopup::Support { node, .. } => trf!(
            "Add support \u{2014} Node N{}",
            "添加支承 — 节点 N{}",
            node.0
        ),
        BoundaryPopup::NodeLoad { node, .. } => {
            trf!(
                "Add nodal load \u{2014} Node N{}",
                "添加节点荷载 — 节点 N{}",
                node.0
            )
        }
        BoundaryPopup::MemLoad { member, .. } => {
            trf!(
                "Add member load \u{2014} Member M{}",
                "添加构件荷载 — 构件 M{}",
                member.0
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
        ui.label(egui::RichText::new(trs(err)).color(text.error));
    }
    match pop {
        BoundaryPopup::Support { spec, .. } => {
            ui.label(tr("Support type:"));
            ui.horizontal(|ui| {
                for (label, preset) in [
                    ("Fixed", SupportSpec::fixed as fn() -> SupportSpec),
                    ("Pinned", SupportSpec::pinned),
                    ("Custom", SupportSpec::free),
                ] {
                    if ui
                        .selectable_label(spec.label() == label, trs(label))
                        .clicked()
                    {
                        *spec = preset();
                    }
                }
            });
            ui.label(tr("DOFs (checked = constrained to 0):"));
            for dof in Dof3D::ALL {
                let mut constrained = spec.dof(dof).is_some();
                if ui.checkbox(&mut constrained, trs(dof.name())).changed() {
                    spec.set_dof(dof, if constrained { Some(0.0) } else { None });
                }
            }
        }
        BoundaryPopup::NodeLoad { load, .. } => {
            let units = app.display_units();
            super::nx::p2::nodal_load_heading(app, ui);
            egui::Grid::new("boundary_nodal_load_grid")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    ui.strong(trs(units.header(tr("Force"), Quantity::Force)));
                    ui.strong(trs(units.header(tr("Moment"), Quantity::Moment)));
                    ui.end_row();
                    for (axis, f, m) in [
                        ("x", &mut load.fx, &mut load.mx),
                        ("y", &mut load.fy, &mut load.my),
                        ("z", &mut load.fz, &mut load.mz),
                    ] {
                        ui.label(format!("{axis}:"));
                        ui.add(
                            unit_drag(f, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e12..=1e12),
                        );
                        ui.label(format!("{axis}:"));
                        ui.add(
                            unit_drag(m, units, Quantity::Moment)
                                .speed(100.0)
                                .range(-1e12..=1e12),
                        );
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
            let units = app.display_units();
            ui.label(trf!(
                "Uniform load (local coords, {}):",
                "均布荷载（局部坐标，{}）：",
                units.label(Quantity::ForcePerLength)
            ));
            egui::Grid::new("boundary_member_load_grid")
                .num_columns(2)
                .spacing([8.0, 3.0])
                .show(ui, |ui| {
                    for (label, value) in [
                        ("qx (axial):", qx),
                        ("qy (transverse):", qy),
                        ("qz (transverse):", qz),
                    ] {
                        ui.label(trs(label));
                        ui.add(
                            unit_drag(value, units, Quantity::ForcePerLength)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                    }
                });
            ui.checkbox(add_point, tr("Add a point load"));
            if *add_point {
                ui.label(trf!(
                    "Point load (local coords, {}):",
                    "集中荷载（局部坐标，{}）：",
                    units.label(Quantity::Force)
                ));
                egui::Grid::new("boundary_point_load_grid")
                    .num_columns(2)
                    .spacing([8.0, 3.0])
                    .show(ui, |ui| {
                        ui.label(tr("xi (position):"));
                        ui.add(
                            egui::DragValue::new(xi)
                                .speed(0.05)
                                .range(0.0..=1.0)
                                .fixed_decimals(2),
                        );
                        ui.end_row();
                        ui.label(tr("fx (axial):"));
                        ui.add(
                            unit_drag(fx, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label(tr("fy (transverse):"));
                        ui.add(
                            unit_drag(fy, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                        ui.label(tr("fz (transverse):"));
                        ui.add(
                            unit_drag(fz, units, Quantity::Force)
                                .speed(100.0)
                                .range(-1e8..=1e8),
                        );
                        ui.end_row();
                    });
            }
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button(tr("Apply")).clicked() {
            *apply = true;
        }
        if ui.button(tr("Close")).clicked() {
            *close = true;
        }
    });
}

/// Displacement legend: colour bar over the effective legend range
/// `[lo, hi]` (display units), `ticks` from the legend settings, the peak
/// value, banded colours / out-of-range swatches per `leg`.  PP1: vertical
/// on the right by default, `stack` shifts it below a plate / solid
/// legend already there; horizontal keeps the legacy top-right slot.
#[allow(clippy::too_many_arguments)]
pub(crate) fn draw_contour_legend(
    painter: &egui::Painter,
    rect: egui::Rect,
    stack: f32,
    title: &str,
    lo: f64,
    hi: f64,
    max: f64,
    ticks: &[f64],
    leg: &viewport_poc::result_view::LegendSettings,
    pal: ViewportPalette,
) {
    let frame = draw_legend_bar(painter, rect, true, stack, title, lo, hi, ticks, leg, pal);
    match leg.orientation {
        viewport_poc::result_view::LegendOrientation::Vertical => {
            painter.text(
                egui::pos2(frame.min.x + 8.0, frame.max.y - 4.0),
                egui::Align2::LEFT_BOTTOM,
                format!("max {}", fmt_eng(max)),
                egui::FontId::proportional(9.0),
                pal.label,
            );
        }
        viewport_poc::result_view::LegendOrientation::Horizontal => {
            painter.text(
                egui::pos2(frame.max.x - 10.0, frame.min.y + 5.0),
                egui::Align2::RIGHT_TOP,
                format!("max {}", fmt_eng(max)),
                egui::FontId::proportional(9.0),
                pal.label,
            );
        }
    }
}

/// Signed colour-map legend `[min, max]` (plate / solid contours), values
/// already in display units.  PP1: vertical on the right by default
/// (stacked above the displacement legend); horizontal keeps the legacy
/// top-left slot.
#[allow(clippy::too_many_arguments)]
pub(crate) fn draw_range_legend(
    painter: &egui::Painter,
    rect: egui::Rect,
    title: &str,
    min: f64,
    max: f64,
    ticks: &[f64],
    leg: &viewport_poc::result_view::LegendSettings,
    pal: ViewportPalette,
) {
    let right = leg.orientation == viewport_poc::result_view::LegendOrientation::Vertical;
    draw_legend_bar(painter, rect, right, 0.0, title, min, max, ticks, leg, pal);
}

/// Shared legend box (PP1): title, colour bar (64 samples coloured through
/// the legend settings, so manual divisions show as bands), ticks thinned
/// so labels never overlap, and the out-of-range swatches.  Vertical:
/// max at the top, tick labels left of the bar.  Returns the frame rect.
#[allow(clippy::too_many_arguments)]
fn draw_legend_bar(
    painter: &egui::Painter,
    rect: egui::Rect,
    right: bool,
    stack: f32,
    title: &str,
    lo: f64,
    hi: f64,
    ticks: &[f64],
    leg: &viewport_poc::result_view::LegendSettings,
    pal: ViewportPalette,
) -> egui::Rect {
    use viewport_poc::result_view::LegendOrientation;
    let (fw, fh) = leg.frame_size();
    let (ox, oy) = leg.frame_origin(rect.width(), rect.height(), right, stack);
    let frame = egui::Rect::from_min_size(rect.min + egui::vec2(ox, oy), egui::vec2(fw, fh));
    painter.rect_filled(frame, 4.0, pal.legend_bg);
    painter.rect_stroke(
        frame,
        4.0,
        egui::Stroke::new(1.0_f32, pal.legend_border),
        egui::StrokeKind::Inside,
    );
    // Title, shrunk to fit the frame width (vertical frames are narrow).
    let mut title_size = 11.0f32;
    loop {
        let g = painter.layout_no_wrap(
            title.to_string(),
            egui::FontId::proportional(title_size),
            pal.label,
        );
        if g.size().x <= fw - 16.0 || title_size <= 8.0 {
            painter.galley(frame.min + egui::vec2(8.0, 5.0), g, pal.label);
            break;
        }
        title_size -= 1.0;
    }
    let n = 64;
    let colour = |t: f64| {
        let tc = leg.colour_t(lo + t * (hi - lo), lo, hi).unwrap_or(t);
        let [r, g, b] = viewport_poc::display::contour_color(tc);
        egui::Color32::from_rgb(r, g, b)
    };
    let span = hi - lo;
    let frac = |v: f64| {
        if span.abs() > 0.0 {
            ((v - lo) / span).clamp(0.0, 1.0) as f32
        } else {
            0.5
        }
    };
    let font = egui::FontId::proportional(9.0);
    match leg.orientation {
        LegendOrientation::Vertical => {
            let bar = egui::Rect::from_min_size(
                egui::pos2(
                    frame.max.x - 26.0,
                    frame.min.y + viewport_poc::result_view::LEGEND_TITLE_H + 4.0,
                ),
                egui::vec2(12.0, leg.length()),
            );
            for j in 0..n {
                // j = 0 at the bottom (lo), max at the top.
                let t = (j as f64 + 0.5) / n as f64;
                let y1 = bar.max.y - bar.height() * j as f32 / n as f32;
                let y0 = bar.max.y - bar.height() * (j + 1) as f32 / n as f32 - 0.5;
                painter.rect_filled(
                    egui::Rect::from_min_max(egui::pos2(bar.min.x, y0), egui::pos2(bar.max.x, y1)),
                    0.0,
                    colour(t),
                );
            }
            if let Some([r, g, b]) = leg.out_of_range.rgb() {
                let c = egui::Color32::from_rgb(r, g, b);
                for y in [bar.min.y - 7.0, bar.max.y + 1.0] {
                    painter.rect_filled(
                        egui::Rect::from_min_size(egui::pos2(bar.min.x, y), egui::vec2(12.0, 6.0)),
                        1.0,
                        c,
                    );
                }
            }
            // Tick labels left of the bar, thinned to ≥ 12 px spacing
            // (the end labels win; every tick keeps its mark).
            let ys: Vec<f32> = ticks
                .iter()
                .map(|&v| bar.max.y - bar.height() * frac(v))
                .collect();
            let last = ticks.len().saturating_sub(1);
            let mut shown = vec![false; ticks.len()];
            if !ticks.is_empty() {
                // End labels win; middle labels keep ≥ 12 px from the
                // label above and from the bottom (min) label.
                shown[0] = true;
                shown[last] = true;
                let mut above = ys[last];
                for k in (1..last).rev() {
                    if ys[k] - above >= 12.0 && ys[0] - ys[k] >= 12.0 {
                        shown[k] = true;
                        above = ys[k];
                    }
                }
            }
            for (k, &y) in ys.iter().enumerate() {
                painter.line_segment(
                    [egui::pos2(bar.min.x - 4.0, y), egui::pos2(bar.min.x, y)],
                    egui::Stroke::new(1.0_f32, pal.label),
                );
                if shown[k] {
                    painter.text(
                        egui::pos2(bar.min.x - 7.0, y),
                        egui::Align2::RIGHT_CENTER,
                        fmt_tick(ticks[k]),
                        font.clone(),
                        pal.label,
                    );
                }
            }
        }
        LegendOrientation::Horizontal => {
            let w = leg.length();
            let bar =
                egui::Rect::from_min_size(frame.min + egui::vec2(10.0, 23.0), egui::vec2(w, 10.0));
            for j in 0..n {
                let t = (j as f64 + 0.5) / n as f64;
                let x0 = bar.min.x + w * j as f32 / n as f32;
                let x1 = bar.min.x + w * (j + 1) as f32 / n as f32 + 0.5;
                painter.rect_filled(
                    egui::Rect::from_min_max(egui::pos2(x0, bar.min.y), egui::pos2(x1, bar.max.y)),
                    0.0,
                    colour(t),
                );
            }
            if let Some([r, g, b]) = leg.out_of_range.rgb() {
                let c = egui::Color32::from_rgb(r, g, b);
                for x in [bar.min.x - 7.0, bar.max.x + 1.0] {
                    painter.rect_filled(
                        egui::Rect::from_min_size(egui::pos2(x, bar.min.y), egui::vec2(6.0, 10.0)),
                        1.0,
                        c,
                    );
                }
            }
            let last = ticks.len().saturating_sub(1);
            let xs: Vec<f32> = ticks.iter().map(|&v| bar.min.x + w * frac(v)).collect();
            let galleys: Vec<_> = ticks
                .iter()
                .map(|&v| painter.layout_no_wrap(fmt_tick(v), font.clone(), pal.label))
                .collect();
            let span_of = |k: usize| -> (f32, f32) {
                let gw = galleys[k].size().x;
                if k == 0 && xs[k] - gw * 0.5 < bar.min.x - 8.0 {
                    (xs[k], xs[k] + gw)
                } else if k == last && xs[k] + gw * 0.5 > bar.max.x + 8.0 {
                    (xs[k] - gw, xs[k])
                } else {
                    (xs[k] - gw * 0.5, xs[k] + gw * 0.5)
                }
            };
            let mut shown = vec![false; ticks.len()];
            let mut right_edge = f32::NEG_INFINITY;
            let last_left = if ticks.is_empty() {
                f32::INFINITY
            } else {
                span_of(last).0
            };
            for (k, sh) in shown.iter_mut().enumerate() {
                let (l, r) = span_of(k);
                if k == last || (l > right_edge + 4.0 && r + 4.0 < last_left) {
                    *sh = true;
                    right_edge = r;
                }
            }
            for (k, x) in xs.iter().copied().enumerate() {
                painter.line_segment(
                    [egui::pos2(x, bar.max.y), egui::pos2(x, bar.max.y + 4.0)],
                    egui::Stroke::new(1.0_f32, pal.label),
                );
                if shown[k] {
                    let (l, _) = span_of(k);
                    painter.galley(
                        egui::pos2(l, bar.max.y + 5.0),
                        galleys[k].clone(),
                        pal.label,
                    );
                }
            }
        }
    }
    frame
}

/// PP1 contour lines + extrema markers over a surface field.  `lo..hi` is
/// the effective legend range (SI), `to_display` converts values for
/// labels.  Lines are the level sets of the nodal-averaged field
/// (marching triangles, `viewport_poc::post_viz`); labels are thinned in
/// screen space so they never pile up.
#[allow(clippy::too_many_arguments)]
fn draw_field_overlay(
    painter: &egui::Painter,
    rect: egui::Rect,
    camera: &Camera3D,
    cut: &SectionCut,
    faces: &[Vec<usize>],
    positions: &[[f64; 3]],
    values: &[f64],
    lo: f64,
    hi: f64,
    pv: &viewport_poc::result_view::PostVizSettings,
    to_display: &dyn Fn(f64) -> f64,
    pal: ViewportPalette,
) {
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    if pv.contour_lines && hi > lo {
        let levels = viewport_poc::post_viz::contour_levels(lo, hi, pv.contour_levels);
        let segs = viewport_poc::post_viz::contour_segments(faces, positions, values, &levels);
        // Dark line with a pale halo reads on every colour-map band.
        let halo = egui::Color32::from_rgba_unmultiplied(255, 255, 255, 110);
        let line = egui::Color32::from_rgba_unmultiplied(20, 20, 30, 200);
        let mut label_pts: Vec<egui::Pos2> = Vec::new();
        for seg in &segs {
            // Respect the section cut (segment midpoint on the kept side).
            let mid3 = [
                0.5 * (seg.a[0] + seg.b[0]),
                0.5 * (seg.a[1] + seg.b[1]),
                0.5 * (seg.a[2] + seg.b[2]),
            ];
            if !cut.keeps(mid3) {
                continue;
            }
            let (Some(a), Some(b)) = (camera.project(seg.a, w, h), camera.project(seg.b, w, h))
            else {
                continue;
            };
            let (pa, pb) = (scr(&a, rect), scr(&b, rect));
            painter.line_segment([pa, pb], egui::Stroke::new(pv.contour_width + 1.4, halo));
            painter.line_segment([pa, pb], egui::Stroke::new(pv.contour_width, line));
            if pv.contour_labels && label_pts.len() < 48 {
                let mid = pa + (pb - pa) * 0.5;
                if rect.contains(mid) && label_pts.iter().all(|q| q.distance(mid) >= 72.0) {
                    label_pts.push(mid);
                    let text = fmt_tick(to_display(seg.level));
                    let g =
                        painter.layout_no_wrap(text, egui::FontId::proportional(9.0), pal.label);
                    let bg = egui::Rect::from_center_size(mid, g.size() + egui::vec2(5.0, 3.0));
                    painter.rect_filled(bg, 2.0, pal.legend_bg);
                    painter.galley(mid - g.size() * 0.5, g, pal.label);
                }
            }
        }
    }
    if pv.extrema_markers {
        draw_extrema(
            painter, rect, camera, cut, positions, values, to_display, pal,
        );
    }
}

/// PP1 max / min markers (diamond + value) on a nodal field.
#[allow(clippy::too_many_arguments)]
fn draw_extrema(
    painter: &egui::Painter,
    rect: egui::Rect,
    camera: &Camera3D,
    cut: &SectionCut,
    positions: &[[f64; 3]],
    values: &[f64],
    to_display: &dyn Fn(f64) -> f64,
    pal: ViewportPalette,
) {
    let Some((lo, hi)) = viewport_poc::post_viz::field_extrema(positions, values) else {
        return;
    };
    if !(hi.value > lo.value) {
        return;
    }
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    for (e, tag, col) in [
        (hi, "max", egui::Color32::from_rgb(230, 40, 40)),
        (lo, "min", egui::Color32::from_rgb(40, 90, 230)),
    ] {
        if !cut.keeps(e.pos) {
            continue;
        }
        let Some(p) = camera.project(e.pos, w, h) else {
            continue;
        };
        let c = scr(&p, rect);
        if !rect.expand(40.0).contains(c) {
            continue;
        }
        let r = 6.0f32;
        let diamond = vec![
            c + egui::vec2(0.0, -r),
            c + egui::vec2(r, 0.0),
            c + egui::vec2(0.0, r),
            c + egui::vec2(-r, 0.0),
        ];
        painter.add(egui::Shape::convex_polygon(
            diamond,
            col,
            egui::Stroke::new(1.2_f32, egui::Color32::WHITE),
        ));
        let text = format!("{tag} {}", fmt_tick(to_display(e.value)));
        let g = painter.layout_no_wrap(text, egui::FontId::proportional(10.0), pal.label);
        let anchor = c + egui::vec2(9.0, -9.0);
        let bg = egui::Rect::from_min_size(anchor, g.size() + egui::vec2(6.0, 4.0));
        painter.rect_filled(bg, 2.0, pal.legend_bg);
        painter.galley(anchor + egui::vec2(3.0, 2.0), g, pal.label);
    }
}

/// Compact tick label, 4 significant digits (`0`, `2.5`, `-1.005e4`).
fn fmt_tick(v: f64) -> String {
    if v == 0.0 || !v.is_finite() {
        return if v == 0.0 { "0".into() } else { format!("{v}") };
    }
    let a = v.abs();
    if (1e-3..1e4).contains(&a) {
        let dec = (3 - a.log10().floor() as i32).clamp(0, 6) as usize;
        let s = format!("{v:.dec$}");
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s
        }
    } else {
        let s = format!("{v:.3e}");
        let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
        let m = if m.contains('.') {
            m.trim_end_matches('0').trim_end_matches('.')
        } else {
            m
        };
        format!("{m}e{e}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// UI-leftovers round: the bottom-left help text stays left of the view
    /// cube and the view tabs (wraps to ≤ 2 rows, then elides) in EN and ZH
    /// at 1280 / 1600 px viewports.
    #[test]
    fn help_text_never_reaches_cube_or_tabs() {
        let _guard = crate::ui::LANG_TEST_LOCK.lock().unwrap();
        let ctx = egui::Context::default();
        crate::ui::fonts::install(&ctx);
        // G3: help line generated from the binding table, both languages.
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::En);
        let en = help_bindings();
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::Zh);
        let zh = help_bindings();
        assert!(en.contains("Shift+F") && zh.contains("缩放至选择集"));
        for vw in [1280.0f32, 1600.0, 900.0] {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(vw, 800.0),
                )),
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                egui::CentralPanel::default().show(root, |ui| {
                    let painter = ui.painter().clone();
                    let rect =
                        egui::Rect::from_min_size(egui::pos2(0.0, 150.0), egui::vec2(vw, 420.0));
                    let pal = ViewportPalette::for_theme(true);
                    for prefs in [
                        viewport_poc::display::ViewPrefs::default(),
                        viewport_poc::display::ViewPrefs {
                            view_tabs: false,
                            ..Default::default()
                        },
                    ] {
                        let cube = view_cube_rect(rect);
                        let limit = help_right_limit(&prefs, rect, &painter);
                        assert!(limit <= cube.min.x - 12.0 + 1e-3);
                        for text in [&en, &zh] {
                            let r = draw_help_text(&prefs, text, rect, &painter, pal);
                            assert!(
                                r.right() <= limit + 0.5,
                                "{vw}: help right {} > limit {limit}",
                                r.right()
                            );
                            assert!(r.height() < 2.0 * 11.0 * 1.6, "{vw}: more than two rows");
                            assert!(r.bottom() < rect.bottom());
                        }
                    }
                });
            }));
        }
    }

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
        // Ctrl+Shift removes (interaction & selection round; matches the
        // subtracting box / polygon select).
        assert_eq!(click_select(mods(false, true, true)), ClickSelect::Remove);
    }
}

#[cfg(test)]
mod geom_cache_tests {
    use super::*;
    use viewport_poc::edit_model::{EditModel, NodeId};
    use viewport_poc::persistence;
    use viewport_poc::selection::SelectionState;
    use viewport_poc::units::{ForceUnit, LengthUnit, UnitSystem};

    fn app() -> ViewportApp {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-geomcache-test-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(4.0, 0.0, 0.0).unwrap();
        let c = m.add_node(4.0, 3.0, 0.0).unwrap();
        m.add_member(a, b).unwrap();
        m.add_member(b, c).unwrap();
        m.set_support(a, SupportSpec::fixed()).unwrap();
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app
    }

    /// One viewport frame through the real cache path.
    fn frame(app: &mut ViewportApp) -> gl_renderer::GlGeometry {
        let mut cache = std::mem::take(&mut app.geom_cache);
        let scene = app.scene.take().expect("scene");
        let g = frame_geometry(&mut cache, app, &scene, 1.5, 1.0, ViewportPalette::dark());
        app.scene = Some(scene);
        app.geom_cache = cache;
        g
    }

    fn builds(app: &ViewportApp) -> (u64, u64) {
        (app.geom_cache.mesh_builds, app.geom_cache.overlay_builds)
    }

    #[test]
    fn camera_only_changes_rebuild_nothing() {
        let mut app = app();
        let g0 = frame(&mut app);
        assert_eq!(builds(&app), (1, 1));
        for k in 0..20 {
            app.camera.orbit(0.05, 0.01);
            app.camera.zoom(if k % 2 == 0 { 0.9 } else { 1.1 });
            app.camera.pan(3.0, -2.0);
            let g = frame(&mut app);
            // The very same cached meshes are shared, only the matrix moved.
            assert!(std::sync::Arc::ptr_eq(&g.mesh, &g0.mesh));
            assert!(std::sync::Arc::ptr_eq(&g.overlay, &g0.overlay));
        }
        assert_eq!(
            builds(&app),
            (1, 1),
            "camera moves must not rebuild geometry"
        );
    }

    #[test]
    fn selection_change_rebuilds_only_the_overlay() {
        let mut app = app();
        let g0 = frame(&mut app);
        app.select_only(SelectionState::Node(NodeId(1)));
        let g1 = frame(&mut app);
        assert_eq!(builds(&app), (1, 2));
        assert!(std::sync::Arc::ptr_eq(&g0.mesh, &g1.mesh));
        assert_eq!(
            g1.overlay.points.len(),
            gl_renderer::FLOATS_PER_POINT,
            "one selected node"
        );
        app.select_only(SelectionState::Member(viewport_poc::edit_model::MemberId(
            0,
        )));
        let g2 = frame(&mut app);
        assert_eq!(builds(&app), (1, 3));
        assert!(
            !g2.overlay.solids.is_empty(),
            "selected member re-drawn in the overlay"
        );
        assert!(g2.overlay.points.is_empty());
        // Same selection again: nothing rebuilt.
        frame(&mut app);
        assert_eq!(builds(&app), (1, 3));
        app.clear_selection();
        let g3 = frame(&mut app);
        assert_eq!(builds(&app), (1, 4));
        assert!(g3.overlay.is_empty());
    }

    #[test]
    fn node_edit_and_undo_rebuild_the_scene_mesh() {
        let mut app = app();
        let g0 = frame(&mut app);
        app.apply_node_edit(NodeId(2), 4.0, 5.0, 0.0);
        let g1 = frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, 2, "an edit rebuilds the mesh");
        assert!(!std::sync::Arc::ptr_eq(&g0.mesh, &g1.mesh));
        assert_ne!(g0.mesh.points, g1.mesh.points, "moved node marker");
        app.do_undo();
        let g2 = frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, 3, "undo rebuilds the mesh");
        assert_eq!(
            g0.mesh.points, g2.mesh.points,
            "undo restores the node marker"
        );
        assert_eq!(
            g0.mesh.solids, g2.mesh.solids,
            "undo restores the member solids"
        );
    }

    #[test]
    fn display_option_change_rebuilds_the_scene_mesh() {
        let mut app = app();
        frame(&mut app);
        app.display.hide_node(NodeId(2));
        let g = frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, 2);
        assert_eq!(
            g.mesh.points.len(),
            2 * gl_renderer::FLOATS_PER_POINT,
            "hidden node dropped"
        );
        frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, 2);
    }

    #[test]
    fn unit_and_language_switches_keep_geometry_correct() {
        let mut app = app();
        let g0 = frame(&mut app);
        // Unit switch: a (display-only) settings edit — the geometry is in
        // SI internally and must come out identical.
        let mut s = *app.project.model.as_ref().unwrap().settings();
        s.units = UnitSystem::new(ForceUnit::KN, LengthUnit::Mm);
        app.apply_settings(s, "units");
        let g1 = frame(&mut app);
        assert_eq!(g0.mesh.solids, g1.mesh.solids);
        assert_eq!(g0.mesh.points, g1.mesh.points);
        // Language switch: the geometry has no text, so nothing is rebuilt
        // (restore the language immediately; it is process-global).
        let before = builds(&app);
        let _g = crate::ui::LANG_TEST_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let prev = viewport_poc::i18n::lang();
        viewport_poc::i18n::set_lang(prev.other());
        let g2 = frame(&mut app);
        viewport_poc::i18n::set_lang(prev);
        assert_eq!(builds(&app), before);
        assert!(std::sync::Arc::ptr_eq(&g1.mesh, &g2.mesh));
    }

    #[test]
    fn result_change_rebuilds_via_the_generation_counter() {
        // Polish round, item 5: the cache keys on Project::result_gen, not
        // on a per-frame content hash — every result change must bump it.
        let mut app = app();
        let mut m = app.project.model.clone().unwrap();
        m.set_nodal_load(
            NodeId(2),
            viewport_poc::edit_model::NodalLoadSpec::new(5e3, 0.0, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app.display.mode = ResultViewMode::Deformed;
        frame(&mut app);
        let b0 = app.geom_cache.mesh_builds;
        // 1. A solve installs a result → rebuild.
        let g0 = app.project.result_gen();
        app.project.solve().expect("solve");
        assert_ne!(app.project.result_gen(), g0);
        let g1 = frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, b0 + 1, "new result rebuilds");
        // 2. Unchanged result: no rebuild on later frames.
        frame(&mut app);
        frame(&mut app);
        assert_eq!(
            app.geom_cache.mesh_builds,
            b0 + 1,
            "same result, no rebuild"
        );
        // 3. In-place change of the *same* result object (same address,
        //    same sizes — invisible to identity checks) through
        //    analysis_mut → generation bump → rebuild with the new data.
        let gen_before = app.project.result_gen();
        for c in &mut app.project.analysis_mut().unwrap().cases {
            // Non-uniform, so an auto-normalised deformation scale still
            // changes the drawn shape.
            for (i, v) in c.result.displacements.iter_mut().enumerate() {
                *v = *v * (1.0 + (i % 3) as f64) + 1e-3 * (i % 2) as f64;
            }
        }
        assert_ne!(app.project.result_gen(), gen_before);
        let g2 = frame(&mut app);
        assert_eq!(
            app.geom_cache.mesh_builds,
            b0 + 2,
            "in-place result change rebuilds"
        );
        assert_ne!(
            g1.mesh.points, g2.mesh.points,
            "deformed markers follow the new result"
        );
        // 4. A failed solve hides the result → rebuild (base geometry only).
        app.project.mark_solve_failed("x".into());
        frame(&mut app);
        assert_eq!(app.geom_cache.mesh_builds, b0 + 3);
    }

    #[test]
    fn node_markers_are_screen_sized_not_model_sized() {
        // Scale the whole model ×100: the marker size (px) must not change,
        // while the support glyph follows the model scale.
        let mut small = app();
        let gs = frame(&mut small);
        let mut big = app();
        let mut m = big.project.model.clone().unwrap();
        for (id, x, y) in [(0, 0.0, 0.0), (1, 400.0, 0.0), (2, 400.0, 300.0)] {
            m.update_node(NodeId(id), x, y, 0.0).unwrap();
        }
        big.project.load_model("big".into(), m);
        big.rebuild_scene();
        let gb = frame(&mut big);
        let px = |g: &gl_renderer::GlGeometry| g.mesh.points[7];
        assert_eq!(px(&gs), px(&gb));
        assert_eq!(
            px(&gs),
            viewport_poc::display::RenderQuality::DEFAULT_NODE_PX
        );
    }
}

/// Debug screenshot hook: `NX_GUI3_DEMO=hover|filter|legend` (debug
/// builds only) — portal frame for hover / filter, solved deformed
/// with the legend dialog for legend.
#[cfg(debug_assertions)]
pub(crate) fn apply_gui3_demo(app: &mut ViewportApp) {
    let Ok(scenario) = std::env::var("NX_GUI3_DEMO") else {
        return;
    };
    app.project.load_model(
        "G3 demo portal".into(),
        viewport_poc::model::PresetModel::Portal.build_edit(),
    );
    app.history.clear();
    app.rebuild_scene();
    app.display.show_node_labels = false;
    app.fit_view_tight(1.98);
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.bottom_dock_collapsed = true;
    match scenario.as_str() {
        "hover" => {
            // Hover the beam midpoint (modeling mode: pre-highlight +
            // one-line entity tooltip).
            if let Some(scene) = &app.scene
                && scene.member_nodes.len() > 1
            {
                let (ni, nj) = scene.member_nodes[1];
                let (a, b) = (scene.node_positions[ni], scene.node_positions[nj]);
                app.results_view.demo_hover = Some([
                    0.5 * (a[0] + b[0]),
                    0.5 * (a[1] + b[1]),
                    0.5 * (a[2] + b[2]),
                ]);
            }
        }
        "filter" => {
            app.sel_filter.nodes = false;
            app.select_all_visible();
            app.view_options_open = true;
            app.demo_box_band = Some(egui::Rect::from_min_size(
                egui::pos2(500.0, 190.0),
                egui::vec2(580.0, 460.0),
            ));
        }
        "legend" => {
            app.run_solve();
            app.display.mode = ResultViewMode::Deformed;
            app.display.deformation_scale = 10.0;
            app.results_view.legend_dialog = true;
        }
        _ => {}
    }
}
