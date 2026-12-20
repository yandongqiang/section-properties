//! Snap & views round (2026-12): point picking with **snap** (node /
//! element mid-point / point grid), **Zoom Window**, **Previous View**,
//! **Named View** (saved in the project file), **crossing** box select
//! and **Select Previous**.
//!
//! The geometry is GUI-free and unit-tested in `structural_model::snap` /
//! `structural_model::views` / `structural_model::select`; this module
//! collects viewport input, draws the markers and the dialogs, and writes a
//! picked point into the field that asked for it.  Picking never edits the
//! model: it only fills a dialog field (the user still presses Apply), so
//! existing node coordinates are never altered by snapping.
//!
//! Civil NX reference (midas Civil *Getting Started*, “Snap”; midas
//! online help View › Grids / Select): Point Grid Snap, Line Grid Snap,
//! Node Snap, Element Snap (mid-point of a line element) and Snap All are
//! status-bar toggles that apply “when nodes or elements are being entered
//! with the mouse” (verified-secondary); the point grid lies on the UCS x–y
//! plane (verified-secondary).  The initial on/off state and spacing are
//! not documented, so our defaults are **partial**.  Line Grid Snap is not
//! implemented (no user line grid yet).

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use structural_model::snap::{self, Candidate, SnapKind, SnapPrefs, SnapResult};
use structural_model::views::{ProjectViews, ViewHistory, ViewState};
use viewport_poc::app_state::AppMessage;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::selection::SelectionSet;
use viewport_poc::trf;
use viewport_poc::units::Quantity;

use super::super::theme;
use super::p2::{fmt_num, unit_drag};

/// Commands of this round (ribbon, menus, palette).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SvCmd {
    /// Snap master switch (F9).
    ToggleSnap,
    /// Snap settings dialog.
    SnapSettings,
    /// Zoom Window: the next left drag (or two clicks) zooms to a rectangle.
    ZoomWindow,
    /// Previous View (Shift+Z).
    PreviousView,
    /// Named View dialog.
    NamedViews,
    /// Re-select the previous selection set.
    SelectPrevious,
    /// Box select by drag direction (crossing right-to-left) on / off.
    ToggleCrossing,
}

impl SvCmd {
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [SvCmd; 7] = [
        SvCmd::ToggleSnap,
        SvCmd::SnapSettings,
        SvCmd::ZoomWindow,
        SvCmd::PreviousView,
        SvCmd::NamedViews,
        SvCmd::SelectPrevious,
        SvCmd::ToggleCrossing,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            SvCmd::ToggleSnap => "Snap On / Off",
            SvCmd::SnapSettings => "Snap Settings",
            SvCmd::ZoomWindow => "Zoom Window",
            SvCmd::PreviousView => "Previous View",
            SvCmd::NamedViews => "Named View",
            SvCmd::SelectPrevious => "Select Previous",
            SvCmd::ToggleCrossing => "Crossing Select by Drag Direction",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            SvCmd::ToggleSnap => "snap.toggle",
            SvCmd::SnapSettings => "snap.settings",
            SvCmd::ZoomWindow => "view.zoom_window",
            SvCmd::PreviousView => "view.previous",
            SvCmd::NamedViews => "view.named",
            SvCmd::SelectPrevious => "selection.previous",
            SvCmd::ToggleCrossing => "selection.crossing_by_direction",
        }
    }
}

/// The dialog field a point pick fills.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PickTarget {
    /// Node / Element window: first point (Create Nodes coordinates,
    /// Create Elements node i).
    OpVec,
    /// Node / Element window: second point (Create Elements node j,
    /// rotation axis point, scale centre).
    OpPoint,
    /// Create Elements: node i, then node j automatically.
    OpVecThenPoint,
    /// Define UCS: origin / point on +x / point in x-y.
    UcsOrigin,
    UcsOnX,
    UcsInXy,
    /// Select Plane: node k of the three (node snap only).
    PlaneNode(usize),
    /// Structure wizard insertion point.
    WizardOrigin,
}

impl PickTarget {
    /// Node snap only (the field takes a node number).
    pub fn nodes_only(self) -> bool {
        matches!(self, PickTarget::PlaneNode(_))
    }

    /// The pick that follows automatically (node i → node j; plane node
    /// 1 → 2 → 3).
    pub fn next(self) -> Option<PickTarget> {
        match self {
            PickTarget::OpVecThenPoint => Some(PickTarget::OpPoint),
            PickTarget::PlaneNode(k) if k < 2 => Some(PickTarget::PlaneNode(k + 1)),
            _ => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            PickTarget::OpVec | PickTarget::OpVecThenPoint => "Pick point 1",
            PickTarget::OpPoint => "Pick point 2",
            PickTarget::UcsOrigin => "Pick UCS origin",
            PickTarget::UcsOnX => "Pick point on +x",
            PickTarget::UcsInXy => "Pick point in x-y",
            PickTarget::PlaneNode(_) => "Pick a node",
            PickTarget::WizardOrigin => "Pick insertion point",
        }
    }
}

/// Named View dialog draft.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NamedViewDraft {
    pub new_name: String,
    /// Row being renamed and its buffer.
    pub renaming: Option<(String, String)>,
    pub error: Option<String>,
}

/// State of this round.
#[derive(Debug, Default)]
pub struct SnapViewUi {
    pub history: ViewHistory,
    /// Zoom Window mode armed; `zoom_start` = first corner (screen).
    pub zoom_window: bool,
    pub zoom_start: Option<egui::Pos2>,
    /// Active point pick.
    pub pick: Option<PickTarget>,
    /// Snap result under the cursor while picking.
    pub hover: Option<SnapResult>,
    /// Named views of the open project and the last saved copy.
    pub named: ProjectViews,
    pub saved_named: ProjectViews,
    pub named_dialog: Option<NamedViewDraft>,
    pub snap_dialog: bool,
    /// The selection set replaced last (Select Previous).
    pub prev_selection: Option<SelectionSet>,
}

impl SnapViewUi {
    /// A new / opened / cleared project: its named views, a fresh history,
    /// no previous selection, no pending pick.
    pub fn reset_project(&mut self, views: ProjectViews) {
        self.named = views.clone();
        self.saved_named = views;
        self.history.clear();
        self.prev_selection = None;
        self.pick = None;
        self.hover = None;
        self.zoom_window = false;
        self.zoom_start = None;
        if let Some(d) = self.named_dialog.as_mut() {
            *d = NamedViewDraft::default();
        }
    }

    pub fn views_dirty(&self) -> bool {
        self.named != self.saved_named
    }

    pub fn mark_views_saved(&mut self) {
        self.saved_named = self.named.clone();
    }

    /// Pick or zoom-window mode owns the left mouse button.
    pub fn modal(&self) -> bool {
        self.pick.is_some() || self.zoom_window
    }

    pub fn any_dialog_open(&self) -> bool {
        self.named_dialog.is_some() || self.snap_dialog
    }

    pub fn close_dialogs(&mut self) {
        self.named_dialog = None;
        self.snap_dialog = false;
    }
}

/// Help line while picking.
pub const HELP_PICK: &str = "Pick a point: L-click: pick | F9: snap on/off | wheel / M-drag: zoom / pan | R-click / Esc: cancel";
/// Help line in Zoom Window mode.
pub const HELP_ZOOM: &str =
    "Zoom window: L-drag a rectangle (or click two corners) | R-click / Esc: cancel";

pub fn help_text(app: &ViewportApp) -> Option<String> {
    if let Some(t) = app.snapview.pick {
        Some(format!("{} \u{2014} {}", trs(t.label()), tr(HELP_PICK)))
    } else if app.snapview.zoom_window {
        Some(tr(HELP_ZOOM).to_string())
    } else {
        None
    }
}

// ── Pick request from dialogs ────────────────────────────────────────────

fn request_id() -> egui::Id {
    egui::Id::unique("nx_snap_pick_request")
}

/// A small “Pick” button next to a coordinate field: arms point picking in
/// the viewport for `target`.  Highlighted while that pick is active.
pub fn pick_button(ui: &mut egui::Ui, target: PickTarget) {
    let cur = ui
        .ctx()
        .data(|d| d.get_temp::<PickTarget>(egui::Id::unique("nx_snap_pick_active")));
    let same = |a: PickTarget, b: PickTarget| {
        a == b
            || matches!((a, b), (PickTarget::PlaneNode(_), PickTarget::PlaneNode(_)))
            || matches!((a, b), (PickTarget::OpVecThenPoint, PickTarget::OpPoint))
    };
    let active = cur.is_some_and(|c| same(target, c));
    let r = ui
        .add(egui::Button::new(tr("Pick")).small().selected(active))
        .on_hover_text(trs(if target.nodes_only() {
            "Click a node in the viewport (node snap)"
        } else {
            "Click in the viewport; snaps to nodes, element mid-points and the point grid (F9 toggles snap)"
        }));
    if r.clicked() {
        ui.ctx().data_mut(|d| d.insert_temp(request_id(), target));
    }
}

// ── Commands ─────────────────────────────────────────────────────────────

impl ViewportApp {
    pub(crate) fn sv_command_enabled(&self, c: SvCmd) -> Result<(), &'static str> {
        match c {
            SvCmd::PreviousView if self.snapview.history.is_empty() => Err("No previous view"),
            SvCmd::SelectPrevious if self.snapview.prev_selection.is_none() => {
                Err("No previous selection")
            }
            SvCmd::ZoomWindow if self.scene.is_none() => Err("No model loaded"),
            _ => Ok(()),
        }
    }

    pub(crate) fn execute_sv(&mut self, c: SvCmd) {
        match c {
            SvCmd::ToggleSnap => {
                self.snap_prefs.enabled = !self.snap_prefs.enabled;
                self.persist_settings();
            }
            SvCmd::SnapSettings => self.snapview.snap_dialog = true,
            SvCmd::ZoomWindow => {
                // Modal tools are exclusive with M1 modeling mode.
                self.draw.modeling = false;
                self.draw.points.clear();
                self.snapview.pick = None;
                self.snapview.zoom_window = true;
                self.snapview.zoom_start = None;
            }
            SvCmd::PreviousView => self.previous_view(),
            SvCmd::NamedViews => {
                if self.snapview.named_dialog.is_none() {
                    self.snapview.named_dialog = Some(NamedViewDraft {
                        new_name: self.snapview.named.next_name(tr("View")),
                        ..Default::default()
                    });
                }
            }
            SvCmd::SelectPrevious => self.select_previous(),
            SvCmd::ToggleCrossing => {
                self.view_prefs.crossing_by_direction = !self.view_prefs.crossing_by_direction;
                self.persist_settings();
            }
        }
    }

    /// Apply a saved camera state, keeping the persisted projection prefs
    /// (perspective toggle + FOV) in step with it.
    pub(crate) fn apply_view_state(&mut self, s: &ViewState) -> bool {
        if !self.camera.apply_state(s) {
            return false;
        }
        let persp = !s.ortho;
        let fov = (s.fov.to_degrees() as f32).clamp(
            *viewport_poc::display::ViewPrefs::FOV_RANGE.start(),
            *viewport_poc::display::ViewPrefs::FOV_RANGE.end(),
        );
        if self.view_prefs.perspective != persp
            || (persp && (self.view_prefs.fov_degrees - fov).abs() > 1e-3)
        {
            self.view_prefs.perspective = persp;
            if persp {
                self.view_prefs.fov_degrees = fov;
            }
            self.persist_settings();
        }
        true
    }

    pub(crate) fn previous_view(&mut self) {
        match self.snapview.history.previous() {
            Some(s) => {
                self.apply_view_state(&s);
            }
            None => self.messages.push(AppMessage::info(tr("No previous view"))),
        }
    }

    /// Re-select the set replaced last; doing it again swaps back.
    pub(crate) fn select_previous(&mut self) {
        match self.snapview.prev_selection.take() {
            Some(prev) => {
                let cur = self.selected.clone();
                self.set_selection(prev);
                // `set_selection` stored `cur` when it was non-empty; keep it
                // as the next “previous” either way.
                self.snapview.prev_selection = (!cur.is_empty()).then_some(cur);
                self.validate_selection();
            }
            None => self
                .messages
                .push(AppMessage::info(tr("No previous selection"))),
        }
    }

    /// Start a point pick (cancels Zoom Window).
    pub(crate) fn start_pick(&mut self, target: PickTarget) {
        // Modal tools are exclusive with M1 modeling mode.
        self.draw.modeling = false;
        self.draw.points.clear();
        self.snapview.zoom_window = false;
        self.snapview.zoom_start = None;
        self.snapview.pick = Some(target);
        self.snapview.hover = None;
    }

    /// Snap candidates + work-plane hit at viewport-local `cursor`
    /// (dialog point picking: the active UCS x-y plane).
    pub(crate) fn snap_at(
        &self,
        cursor: [f64; 2],
        screen: [f64; 2],
        nodes_only: bool,
    ) -> Option<SnapResult> {
        self.snap_at_plane(cursor, screen, nodes_only, None)
    }

    /// [`snap_at`](Self::snap_at) on an explicit work plane (M1 direct
    /// modeling: XY / XZ / YZ + offset).  `None` = the active UCS plane.
    /// Storey grid-line snap is a plan (XY) concept and only applies
    /// there; axis snap follows the given plane.
    pub(crate) fn snap_at_plane(
        &self,
        cursor: [f64; 2],
        screen: [f64; 2],
        nodes_only: bool,
        plane: Option<structural_model::ucs::Ucs>,
    ) -> Option<SnapResult> {
        let (w, h) = (screen[0], screen[1]);
        let mut prefs = self.snap_prefs;
        if nodes_only {
            prefs = SnapPrefs {
                enabled: true,
                node: true,
                endpoint: false,
                axis: false,
                midpoint: false,
                grid: false,
                underlay: false,
                ..prefs
            };
        }
        let r = prefs.aperture_px;
        let near = |p: [f64; 2]| (p[0] - cursor[0]).abs() <= r && (p[1] - cursor[1]).abs() <= r;
        let mut nodes = Vec::new();
        let mut mids = Vec::new();
        if let Some(scene) = self.scene.as_ref() {
            let pr = self.camera.projector(w, h);
            if prefs.enabled && (prefs.node || prefs.endpoint) {
                // Endpoint-only: restrict candidates to member ends.
                let ends: Option<std::collections::HashSet<usize>> =
                    (!prefs.node && prefs.endpoint).then(|| {
                        scene
                            .member_nodes
                            .iter()
                            .flat_map(|&(a, b)| [a, b])
                            .collect()
                    });
                for (i, &pos) in scene.node_positions.iter().enumerate() {
                    if ends.as_ref().is_some_and(|e| !e.contains(&i)) {
                        continue;
                    }
                    let Some(&id) = scene.node_ids.get(i) else {
                        continue;
                    };
                    if self.display.is_node_hidden(id) || !self.display.section_cut.keeps(pos) {
                        continue;
                    }
                    if let Some(s) = pr.project(pos)
                        && near([s.x, s.y])
                    {
                        nodes.push(Candidate {
                            id: id.0,
                            screen: [s.x, s.y],
                            world: pos,
                        });
                    }
                }
            }
            if prefs.enabled && prefs.midpoint {
                for mi in 0..scene.n_members() {
                    let (Some(&id), Some(&(a, b))) =
                        (scene.member_ids.get(mi), scene.member_nodes.get(mi))
                    else {
                        continue;
                    };
                    if self.display.is_member_hidden(id) {
                        continue;
                    }
                    let (Some(pa), Some(pb)) =
                        (scene.node_positions.get(a), scene.node_positions.get(b))
                    else {
                        continue;
                    };
                    let m = [
                        (pa[0] + pb[0]) * 0.5,
                        (pa[1] + pb[1]) * 0.5,
                        (pa[2] + pb[2]) * 0.5,
                    ];
                    if !self.display.section_cut.keeps(m) {
                        continue;
                    }
                    if let Some(s) = pr.project(m)
                        && near([s.x, s.y])
                    {
                        mids.push(Candidate {
                            id: id.0,
                            screen: [s.x, s.y],
                            world: m,
                        });
                    }
                }
            }
        }
        let ucs = plane.unwrap_or_else(|| self.settings_now_pub().active_ucs());
        let plane_hit = if nodes_only {
            None
        } else {
            let (o, d) = self.camera.screen_ray(cursor[0], cursor[1], w, h);
            snap::ray_work_plane(o, d, &ucs)
        };
        let underlay = if prefs.enabled && prefs.underlay && !nodes_only {
            self.underlay_snap_candidates(cursor, screen, prefs.aperture_px)
        } else {
            Vec::new()
        };
        let resolved = snap::resolve_ext(cursor, &nodes, &mids, &underlay, plane_hit, &ucs, &prefs);
        // Round 3: defined grid lines snap free/grid points in plan.
        if prefs.enabled
            && prefs.grid
            && let Some(r) = resolved
            && matches!(r.kind, SnapKind::Free | SnapKind::Grid | SnapKind::Axis)
            && plane.is_none_or(|u| u.z_axis()[2].abs() > 0.999)
            && let Some(m) = self.project.model.as_ref()
            && !m.loads().storey.grids.is_empty()
        {
            let tol = prefs.grid_dx.max(prefs.grid_dy) * 0.5;
            let (p, hit) =
                viewport_poc::storey::snap_to_grids(r.point, &m.loads().storey.grids, tol);
            if !hit.is_empty() {
                return Some(SnapResult {
                    point: p,
                    kind: SnapKind::Grid,
                });
            }
            return Some(r);
        }
        resolved
    }

    /// Write a picked point into its field.  Never edits the model.
    pub(crate) fn apply_pick(&mut self, target: PickTarget, r: SnapResult) -> Result<(), String> {
        let s = self.settings_now_pub();
        let units = s.units;
        let disp = s.coord_to_display(r.point);
        let gdisp = r.point.map(|c| units.to_display(Quantity::Length, c));
        let no_dialog = || tr("The dialog that asked for the point is closed").to_string();
        match target {
            PickTarget::OpVec | PickTarget::OpVecThenPoint => {
                self.p2.op_window.as_mut().ok_or_else(no_dialog)?.vec = disp;
            }
            PickTarget::OpPoint => {
                self.p2.op_window.as_mut().ok_or_else(no_dialog)?.point = disp;
            }
            PickTarget::UcsOrigin => {
                self.p2.ucs_dialog.as_mut().ok_or_else(no_dialog)?.origin = gdisp
            }
            PickTarget::UcsOnX => self.p2.ucs_dialog.as_mut().ok_or_else(no_dialog)?.on_x = gdisp,
            PickTarget::UcsInXy => self.p2.ucs_dialog.as_mut().ok_or_else(no_dialog)?.in_xy = gdisp,
            PickTarget::PlaneNode(k) => {
                let SnapKind::Node(id) = r.kind else {
                    return Err(tr("Pick a node (node snap)").to_string());
                };
                let d = self.select_ui.by_plane.as_mut().ok_or_else(no_dialog)?;
                if let Some(f) = d.nodes.get_mut(k) {
                    *f = id.to_string();
                }
            }
            PickTarget::WizardOrigin => {
                let d = self.general.draft.as_mut().ok_or_else(no_dialog)?;
                d.place.origin = if d.place.use_ucs {
                    s.active_ucs().to_local(r.point)
                } else {
                    r.point
                };
            }
        }
        Ok(())
    }

    fn settings_now_pub(&self) -> viewport_poc::ucs::ProjectSettings {
        self.project
            .model
            .as_ref()
            .map(|m| *m.settings())
            .unwrap_or_default()
    }
}

/// Status text of a snap result in display units of the active system.
pub fn describe(app: &ViewportApp, r: &SnapResult) -> String {
    let s = app.settings_now_pub();
    let d = s.coord_to_display(r.point);
    let xyz = format!(
        "({}, {}, {}) {}",
        fmt_num(d[0]),
        fmt_num(d[1]),
        fmt_num(d[2]),
        s.units.label(Quantity::Length)
    );
    match r.kind {
        SnapKind::Node(id) => trf!("Node N{id} {xyz}", "节点 N{id} {xyz}"),
        SnapKind::Midpoint(id) => trf!("Mid-point of M{id} {xyz}", "M{id} 中点 {xyz}"),
        SnapKind::Grid => trf!("Grid {xyz}", "网格 {xyz}"),
        SnapKind::Axis => trf!("Axis {xyz}", "轴线 {xyz}"),
        SnapKind::Free => trf!("Free {xyz}", "自由点 {xyz}"),
        SnapKind::Underlay(k) => {
            trf!("{} {xyz}", "{} {xyz}", tr(k.label()))
        }
    }
}

// ── Viewport input + overlay ─────────────────────────────────────────────

/// Viewport input of the modal tools (pick / zoom window) and the view
/// history.  Called once per frame by the viewport before its own click
/// handling; while [`SnapViewUi::modal`] is true the viewport skips box
/// select, click select, quick edit and the context menu.
pub fn viewport_input(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    response: &egui::Response,
    rect: egui::Rect,
    gizmo_rect: egui::Rect,
) {
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let local = |p: egui::Pos2| {
        [
            p.x as f64 - rect.min.x as f64,
            p.y as f64 - rect.min.y as f64,
        ]
    };
    let esc = ctx.input(|i| i.key_pressed(egui::Key::Escape));
    // Pick requested by a dialog's “Pick” button.
    if let Some(t) = ctx.data_mut(|d| {
        let t = d.get_temp::<PickTarget>(request_id());
        d.remove::<PickTarget>(request_id());
        t
    }) {
        app.start_pick(t);
    }
    if let Some(target) = app.snapview.pick {
        ctx.data_mut(|d| d.insert_temp(egui::Id::unique("nx_snap_pick_active"), target));
        app.snapview.hover = response
            .hover_pos()
            .filter(|p| !gizmo_rect.contains(*p))
            .and_then(|p| app.snap_at(local(p), [w, h], target.nodes_only()));
        if esc || response.secondary_clicked() {
            app.snapview.pick = None;
            app.snapview.hover = None;
        } else if response.clicked()
            && let Some(pos) = response.interact_pointer_pos()
            && !gizmo_rect.contains(pos)
        {
            match app.snap_at(local(pos), [w, h], target.nodes_only()) {
                Some(r) => match app.apply_pick(target, r) {
                    Ok(()) => {
                        app.messages.push(AppMessage::info(trf!("Picked: {}", "已拾取：{}", describe(app, &r))));
                        app.snapview.pick = target.next();
                    }
                    Err(e) => app.messages.push(AppMessage::warning(e)),
                },
                None => app.messages.push(AppMessage::warning(tr(
                    "No point here: the view is edge-on to the work plane (UCS x-y) — use node snap or another view",
                ))),
            }
        }
    } else {
        ctx.data_mut(|d| d.remove::<PickTarget>(egui::Id::unique("nx_snap_pick_active")));
        app.snapview.hover = None;
    }
    if app.snapview.zoom_window {
        if esc || response.secondary_clicked() {
            app.snapview.zoom_window = false;
            app.snapview.zoom_start = None;
        } else {
            if response.drag_started_by(egui::PointerButton::Primary) {
                app.snapview.zoom_start = ctx
                    .input(|i| i.pointer.press_origin())
                    .or_else(|| response.interact_pointer_pos());
            }
            let finish = |app: &mut ViewportApp, a: egui::Pos2, b: egui::Pos2| {
                let (pa, pb) = (local(a), local(b));
                if app.camera.zoom_window(pa[0], pa[1], pb[0], pb[1], w, h) {
                    app.snapview.zoom_window = false;
                    app.snapview.zoom_start = None;
                } else {
                    app.snapview.zoom_start = None;
                }
            };
            if response.drag_stopped_by(egui::PointerButton::Primary)
                && let (Some(a), Some(b)) =
                    (app.snapview.zoom_start, response.interact_pointer_pos())
            {
                finish(app, a, b);
            } else if response.clicked()
                && let Some(pos) = response.interact_pointer_pos()
            {
                match app.snapview.zoom_start {
                    None => app.snapview.zoom_start = Some(pos),
                    Some(a) => finish(app, a, pos),
                }
            }
        }
    }
    // Previous View history: record the camera when it is at rest.
    let idle = ctx.input(|i| !i.pointer.any_down() && i.smooth_scroll_delta == egui::Vec2::ZERO);
    let st = app.camera.state();
    app.snapview.history.observe(st, idle);
}

/// Draw the snap marker / zoom rectangle.
pub fn viewport_overlay(
    app: &ViewportApp,
    response: &egui::Response,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: &theme::ViewportPalette,
) {
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let to_screen = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    if app.snapview.zoom_window
        && let Some(a) = app.snapview.zoom_start
        && let Some(b) = response
            .hover_pos()
            .or_else(|| response.interact_pointer_pos())
    {
        let r = egui::Rect::from_two_pos(a, b);
        painter.rect_filled(r, 0.0, pal.band_fill);
        let stroke = egui::Stroke::new(1.5_f32, pal.selected);
        let c = [
            r.left_top(),
            r.right_top(),
            r.right_bottom(),
            r.left_bottom(),
            r.left_top(),
        ];
        painter.extend(egui::Shape::dashed_line(&c, stroke, 6.0, 4.0));
    }
    let Some(hit) = app.snapview.hover else {
        return;
    };
    let Some(p) = to_screen(hit.point) else {
        return;
    };
    let accent = pal.selected;
    let stroke = egui::Stroke::new(2.0_f32, accent);
    match hit.kind {
        SnapKind::Node(_) => {
            painter.rect_stroke(
                egui::Rect::from_center_size(p, egui::vec2(14.0, 14.0)),
                0.0,
                stroke,
                egui::StrokeKind::Middle,
            );
        }
        SnapKind::Midpoint(_) => {
            let s = 8.0;
            painter.add(egui::Shape::closed_line(
                vec![
                    p + egui::vec2(0.0, -s),
                    p + egui::vec2(s * 0.87, s * 0.5),
                    p + egui::vec2(-s * 0.87, s * 0.5),
                ],
                stroke,
            ));
        }
        SnapKind::Grid => {
            // Local patch of the point grid around the snapped point.
            let s = app.settings_now_pub();
            let ucs = s.active_ucs();
            let l = ucs.to_local(hit.point);
            let (dx, dy) = (app.snap_prefs.grid_dx, app.snap_prefs.grid_dy);
            for i in -3..=3 {
                for j in -3..=3 {
                    if let Some(q) =
                        to_screen(ucs.to_global([l[0] + i as f64 * dx, l[1] + j as f64 * dy, 0.0]))
                    {
                        painter.circle_filled(q, 1.6, pal.help);
                    }
                }
            }
            let s = 8.0;
            painter.line_segment([p + egui::vec2(-s, 0.0), p + egui::vec2(s, 0.0)], stroke);
            painter.line_segment([p + egui::vec2(0.0, -s), p + egui::vec2(0.0, s)], stroke);
        }
        SnapKind::Axis => {
            let s = 9.0;
            painter.line_segment([p + egui::vec2(-s, -s), p + egui::vec2(s, s)], stroke);
            painter.line_segment([p + egui::vec2(-s, s), p + egui::vec2(s, -s)], stroke);
        }
        SnapKind::Underlay(_) => {
            let s = 8.0;
            painter.add(egui::Shape::closed_line(
                vec![
                    p + egui::vec2(0.0, -s),
                    p + egui::vec2(s, 0.0),
                    p + egui::vec2(0.0, s),
                    p + egui::vec2(-s, 0.0),
                ],
                stroke,
            ));
        }
        SnapKind::Free => {
            painter.circle_stroke(p, 4.0, egui::Stroke::new(1.5_f32, pal.help));
        }
    }
    let txt = describe(app, &hit);
    let font = egui::FontId::proportional(12.0);
    let galley = painter.layout_no_wrap(txt, font, pal.label);
    let mut pos = p + egui::vec2(12.0, 10.0);
    if pos.x + galley.size().x > rect.max.x - 4.0 {
        pos.x = p.x - 12.0 - galley.size().x;
    }
    if pos.y + galley.size().y > rect.max.y - 4.0 {
        pos.y = p.y - 10.0 - galley.size().y;
    }
    let bg = egui::Rect::from_min_size(pos, galley.size()).expand(3.0);
    painter.rect_filled(bg, 3.0, pal.legend_bg);
    painter.rect_stroke(
        bg,
        3.0,
        egui::Stroke::new(1.0_f32, pal.legend_border),
        egui::StrokeKind::Inside,
    );
    painter.galley(pos, galley, pal.label);
}

// ── Status bar ───────────────────────────────────────────────────────────

/// Status-bar toggles (called inside a right-to-left layout, so added in
/// reverse visual order): SNAP | Node | End | Mid | Axis | Grid.
pub fn status_buttons(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let before = app.snap_prefs;
    let p = &mut app.snap_prefs;
    let toggles: [(&mut bool, &str, &str); 5] = [
        (&mut p.grid, "Grid", "Point-grid snap on the UCS x-y plane"),
        (
            &mut p.axis,
            "Axis",
            "Work-plane axis snap (within half a grid spacing)",
        ),
        (
            &mut p.midpoint,
            "Mid",
            "Element snap: mid-point of a line element",
        ),
        (
            &mut p.endpoint,
            "End",
            "Element end-point snap (member end nodes)",
        ),
        (&mut p.node, "Node", "Node snap"),
    ];
    let enabled = p.enabled;
    for (flag, label, hint) in toggles {
        let r = ui.add_enabled(
            enabled,
            egui::Button::new(theme::small(tr(label)))
                .selected(*flag)
                .small(),
        );
        if r.on_hover_text(tr(hint)).clicked() {
            *flag = !*flag;
        }
    }
    let r = ui
        .add(
            egui::Button::new(theme::small(tr("SNAP")))
                .selected(p.enabled)
                .small(),
        )
        .on_hover_text(tr("Snap on / off (F9); right-click: settings"));
    if r.clicked() {
        p.enabled = !p.enabled;
    }
    if r.secondary_clicked() {
        app.snapview.snap_dialog = true;
    }
    if app.snap_prefs != before {
        app.persist_settings();
    }
}

// ── Dialogs ──────────────────────────────────────────────────────────────

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    if ctx.memory(|m| m.focused().is_none())
        && ctx.input(|i| i.key_pressed(egui::Key::F9) && !i.modifiers.any())
    {
        app.execute_sv(SvCmd::ToggleSnap);
    }
    snap_dialog(app, ctx);
    named_dialog(app, ctx);
}

fn snap_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.snapview.snap_dialog {
        return;
    }
    let units = app.settings_now_pub().units;
    let mut p = app.snap_prefs;
    let before = p;
    let def = SnapPrefs::default();
    let mut open = true;
    let mut close = false;
    egui::Window::new(tr("Snap Settings"))
        .id(egui::Id::unique("nx_snap_settings"))
        .default_pos(egui::pos2(280.0, 170.0))
        .collapsible(false)
        .resizable(false)
        .default_width(380.0)
        .dockable(ctx, egui::Id::unique("nx_snap_settings"), tr("Snap Settings"))
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            ui.set_max_width(420.0);
            egui::Grid::new("nx_snap_grid").num_columns(3).spacing([10.0, 6.0]).show(ui, |ui| {
                ui.checkbox(&mut p.enabled, tr("Snap (F9)"));
                ui.label("");
                if theme::reset_button(ui, p.enabled != def.enabled) {
                    p.enabled = def.enabled;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| ui.checkbox(&mut p.node, tr("Node snap")));
                ui.label("");
                if theme::reset_button(ui, p.node != def.node) {
                    p.node = def.node;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| ui.checkbox(&mut p.endpoint, tr("Element snap (end-point)")));
                ui.label("");
                if theme::reset_button(ui, p.endpoint != def.endpoint) {
                    p.endpoint = def.endpoint;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| ui.checkbox(&mut p.axis, tr("Work-plane axis snap")));
                ui.label("");
                if theme::reset_button(ui, p.axis != def.axis) {
                    p.axis = def.axis;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| ui.checkbox(&mut p.midpoint, tr("Element snap (mid-point)")));
                ui.label("");
                if theme::reset_button(ui, p.midpoint != def.midpoint) {
                    p.midpoint = def.midpoint;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| ui.checkbox(&mut p.grid, tr("Point-grid snap")));
                ui.label("");
                if theme::reset_button(ui, p.grid != def.grid) {
                    p.grid = def.grid;
                }
                ui.end_row();
                ui.add_enabled_ui(p.enabled, |ui| {
                    ui.checkbox(&mut p.underlay, tr("DXF underlay snap"))
                });
                ui.label("");
                if theme::reset_button(ui, p.underlay != def.underlay) {
                    p.underlay = def.underlay;
                }
                ui.end_row();
                ui.label(tr("Grid spacing dx"));
                ui.add(unit_drag(&mut p.grid_dx, units, Quantity::Length).range(1e-6..=1e6).speed(0.01 * units.factor(Quantity::Length)));
                if theme::reset_button(ui, p.grid_dx != def.grid_dx) {
                    p.grid_dx = def.grid_dx;
                }
                ui.end_row();
                ui.label(tr("Grid spacing dy"));
                ui.add(unit_drag(&mut p.grid_dy, units, Quantity::Length).range(1e-6..=1e6).speed(0.01 * units.factor(Quantity::Length)));
                if theme::reset_button(ui, p.grid_dy != def.grid_dy) {
                    p.grid_dy = def.grid_dy;
                }
                ui.end_row();
                ui.label(tr("Capture radius (px)"));
                ui.add(egui::DragValue::new(&mut p.aperture_px).range(2.0..=64.0).speed(0.5));
                if theme::reset_button(ui, p.aperture_px != def.aperture_px) {
                    p.aperture_px = def.aperture_px;
                }
                ui.end_row();
            });
            ui.add_space(4.0);
            ui.add(egui::Label::new(theme::small(tr(
                "Priority: node / end-point > DXF underlay end-point/intersection > mid-point > underlay mid-point > axis / grid > free point. The point grid lies on the x-y plane of the active coordinate system (origin at the UCS origin); the default 1 m spacing matches the ground grid. Direct modeling (M) draws on its own XY / XZ / YZ work plane with the same snap toggles and capture radius.",
            )).color(ui.visuals().weak_text_color())).wrap());
            ui.add(egui::Label::new(theme::small(trf!(
                "Civil NX snap types (node / element / point grid, status-bar toggles): verified-secondary. Default states and spacing: {}.",
                "Civil NX 捕捉类型（节点 / 单元 / 点网格，状态栏开关）：verified-secondary。默认状态与间距：{}。",
                SnapPrefs::DEFAULTS_STATUS
            )).color(ui.visuals().weak_text_color())).wrap());
            ui.add(egui::Label::new(theme::small(tr(
                "Snapping never moves existing nodes: it fills dialog fields, or places new drawn points in modeling mode.",
            )).color(ui.visuals().weak_text_color())).wrap());
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                if ui.add_enabled(!p.is_default(), egui::Button::new(tr("Defaults"))).clicked() {
                    p = SnapPrefs::default();
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    let p = p.sanitized();
    if p != before {
        app.snap_prefs = p;
        app.persist_settings();
    }
    if !open || close {
        app.snapview.snap_dialog = false;
    }
}

fn named_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(mut d) = app.snapview.named_dialog.clone() else {
        return;
    };
    let mut open = true;
    let mut close = false;
    let mut restore: Option<String> = None;
    let mut remove: Option<String> = None;
    let mut rename_ok = false;
    let mut save = false;
    let names: Vec<(String, bool)> = app
        .snapview
        .named
        .named
        .iter()
        .map(|v| (v.name.clone(), v.view.ortho))
        .collect();
    egui::Window::new(tr("Named View"))
        .id(egui::Id::unique("nx_named_views"))
        .default_pos(egui::pos2(280.0, 170.0))
        .collapsible(false)
        .resizable(false)
        .default_width(400.0)
        .dockable(ctx, egui::Id::unique("nx_named_views"), tr("Named View"))
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            ui.set_max_width(440.0);
            ui.horizontal(|ui| {
                ui.label(tr("Name"));
                ui.add(egui::TextEdit::singleline(&mut d.new_name).desired_width(180.0));
                save = ui.button(tr("Save current view")).on_hover_text(tr("An existing view of the same name is replaced")).clicked();
            });
            ui.separator();
            if names.is_empty() {
                ui.label(theme::small(tr("No named views in this project yet.")).color(ui.visuals().weak_text_color()));
            }
            egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
                egui::Grid::new("nx_named_rows").num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                    for (name, ortho) in &names {
                        let editing = d.renaming.as_ref().is_some_and(|(o, _)| o == name);
                        if editing {
                            if let Some((_, buf)) = d.renaming.as_mut() {
                                ui.add(egui::TextEdit::singleline(buf).desired_width(160.0));
                            }
                        } else {
                            ui.label(format!(
                                "{name}  ·  {}",
                                if *ortho { tr("orthographic") } else { tr("perspective") }
                            ));
                        }
                        ui.horizontal(|ui| {
                            if editing {
                                rename_ok = ui.small_button(tr("OK")).clicked();
                                if ui.small_button(tr("Cancel")).clicked() {
                                    d.renaming = None;
                                }
                            } else {
                                if ui.small_button(tr("Restore")).clicked() {
                                    restore = Some(name.clone());
                                }
                                if ui.small_button(tr("Rename")).clicked() {
                                    d.renaming = Some((name.clone(), name.clone()));
                                }
                                if ui.small_button(tr("Delete")).clicked() {
                                    remove = Some(name.clone());
                                }
                            }
                        });
                        ui.end_row();
                    }
                });
            });
            if let Some(e) = &d.error {
                ui.colored_label(ui.visuals().error_fg_color, e);
            }
            ui.add(egui::Label::new(theme::small(tr(
                "Named views are saved with the project file (camera position, orientation, projection and FOV).",
            )).color(ui.visuals().weak_text_color())).wrap());
            ui.horizontal(|ui| {
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if save {
        let st = app.camera.state();
        match app.snapview.named.save(&d.new_name, st) {
            Ok(_) => {
                d.error = None;
                d.new_name = app.snapview.named.next_name(tr("View"));
            }
            Err(e) => d.error = Some(e.message()),
        }
    }
    if let Some(n) = restore
        && let Some(v) = app.snapview.named.get(&n).map(|v| v.view)
    {
        app.apply_view_state(&v);
        d.error = None;
    }
    if let Some(n) = remove {
        if let Err(e) = app.snapview.named.remove(&n) {
            d.error = Some(e.message());
        } else {
            d.error = None;
        }
    }
    if rename_ok && let Some((old, new)) = d.renaming.clone() {
        match app.snapview.named.rename(&old, &new) {
            Ok(()) => {
                d.renaming = None;
                d.error = None;
            }
            Err(e) => d.error = Some(e.message()),
        }
    }
    app.snapview.named_dialog = if open && !close { Some(d) } else { None };
}

/// Debug screenshot hook (snap & views round): `NX_SNAP_DEMO=pick` opens
/// Create Nodes and arms a point pick (hover with the real mouse);
/// `elem` arms the Create Elements i → j pick; `zoom` arms Zoom Window;
/// `named` saves two named views and opens the dialog; `settings` opens
/// Snap Settings.  `NX_SNAP_GRID=<m>` sets the grid spacing.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    if let Some(g) = std::env::var("NX_SNAP_GRID")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
    {
        app.snap_prefs.grid_dx = g;
        app.snap_prefs.grid_dy = g;
    }
    let Ok(v) = std::env::var("NX_SNAP_DEMO") else {
        return;
    };
    app.general.draft = None;
    match v.as_str() {
        "pick" | "elem" => {
            let op = if v == "pick" {
                super::p2::ModelOp::CreateNodes
            } else {
                super::p2::ModelOp::CreateElements
            };
            app.p2.op_window = Some(super::p2::ModelOpState {
                op,
                ..Default::default()
            });
            app.start_pick(if v == "pick" {
                PickTarget::OpVec
            } else {
                PickTarget::OpVecThenPoint
            });
        }
        "zoom" => app.execute_sv(SvCmd::ZoomWindow),
        "named" => {
            let cur = app.camera.state();
            let zh = viewport_poc::i18n::is_zh();
            let _ = app
                .snapview
                .named
                .save(if zh { "全桥轴测" } else { "Overall iso" }, cur);
            let mut top = cur;
            top.elevation = std::f64::consts::FRAC_PI_2 - 1e-3;
            top.ortho = true;
            let _ = app.snapview.named.save(
                if zh {
                    "俯视（平行）"
                } else {
                    "Plan (ortho)"
                },
                top,
            );
            let mut p = cur;
            p.ortho = false;
            p.distance *= 0.6;
            let _ = app.snapview.named.save(
                if zh {
                    "近景透视"
                } else {
                    "Close-up perspective"
                },
                p,
            );
            app.execute_sv(SvCmd::NamedViews);
        }
        "settings" => app.execute_sv(SvCmd::SnapSettings),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every literal passed to `tr` / `trs` here, and every enum label,
    /// has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("snapview.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            let mut from = 0;
            while let Some(p) = src[from..].find(pat) {
                let s = from + p + pat.len();
                let e = s + src[s..].find('"').unwrap();
                let lit = &src[s..e];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
                from = e;
            }
        }
        let mut extra: Vec<&str> = vec![
            HELP_PICK,
            HELP_ZOOM,
            "Click a node in the viewport (node snap)",
            "Click in the viewport; snaps to nodes, element mid-points and the point grid (F9 toggles snap)",
            "No previous view",
            "No previous selection",
            "No model loaded",
            "Grid",
            "Mid",
            "Node",
            "Point-grid snap on the UCS x-y plane",
            "Element snap: mid-point of a line element",
            "Node snap",
        ];
        extra.extend(SvCmd::ALL.iter().map(|c| c.label()));
        extra.extend(
            [
                PickTarget::OpVec,
                PickTarget::OpPoint,
                PickTarget::UcsOrigin,
                PickTarget::UcsOnX,
                PickTarget::UcsInXy,
                PickTarget::PlaneNode(0),
                PickTarget::WizardOrigin,
            ]
            .iter()
            .map(|t| t.label()),
        );
        for s in extra {
            if viewport_poc::i18n::zh(s).is_none() {
                missing.push(s.to_string());
            }
        }
        missing.sort();
        missing.dedup();
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }

    // ── App-level behaviour ─────────────────────────────────────────────

    use crate::ui::nx::p2::{ModelOp, ModelOpState};
    use structural_model::select::RegionRule;
    use viewport_poc::camera::StandardView;
    use viewport_poc::edit_model::{EditModel, NodeId};
    use viewport_poc::selection::{CombineMode, ScreenRect, ScreenRegion, SelectionState};

    const SCREEN: [f64; 2] = [1200.0, 800.0];

    fn app_with(m: EditModel) -> ViewportApp {
        let mut app = ViewportApp::new(
            viewport_poc::persistence::AppSettings::default(),
            std::env::temp_dir().join(format!("sp-snap-test-settings-{}.json", std::process::id())),
            None,
        );
        app.project.load_model("t".into(), m);
        app.rebuild_scene();
        app.camera.set_view(StandardView::Top);
        app.camera.ortho = true;
        app.fit_view();
        app
    }

    /// 3 × 3 nodes at 0, 1, 2 m in the XY plane, plus one member 0 → 2 at
    /// y = 0 (mid-point (1, 0, 0) coincides with a node; members do not
    /// matter for the grid test).
    fn grid_nodes() -> EditModel {
        let mut m = EditModel::new();
        for j in 0..3 {
            for i in 0..3 {
                m.add_node(i as f64, j as f64, 0.0).unwrap();
            }
        }
        m
    }

    fn screen_of(app: &ViewportApp, p: [f64; 3]) -> [f64; 2] {
        let s = app.camera.project(p, SCREEN[0], SCREEN[1]).unwrap();
        [s.x, s.y]
    }

    #[test]
    fn pick_fills_create_node_field_with_snapped_point_and_never_moves_nodes() {
        let mut app = app_with(grid_nodes());
        let fp = app.project.model.as_ref().unwrap().fingerprint();
        app.p2.op_window = Some(ModelOpState {
            op: ModelOp::CreateNodes,
            ..Default::default()
        });
        // 5 px off node (1, 1): node snap.
        let c = screen_of(&app, [1.0, 1.0, 0.0]);
        let r = app
            .snap_at([c[0] + 5.0, c[1] - 3.0], SCREEN, false)
            .unwrap();
        assert!(matches!(r.kind, SnapKind::Node(_)));
        assert_eq!(r.point, [1.0, 1.0, 0.0]);
        app.apply_pick(PickTarget::OpVec, r).unwrap();
        let s = *app.project.model.as_ref().unwrap().settings();
        let want = s.coord_to_display([1.0, 1.0, 0.0]);
        assert_eq!(app.p2.op_window.as_ref().unwrap().vec, want);
        // Away from nodes: point grid (0.25 m) on the UCS x-y plane.
        app.snap_prefs.grid_dx = 0.25;
        app.snap_prefs.grid_dy = 0.25;
        let c = screen_of(&app, [0.43, 1.62, 0.0]);
        let r = app.snap_at(c, SCREEN, false).unwrap();
        assert_eq!(r.kind, SnapKind::Grid);
        assert!(
            (r.point[0] - 0.5).abs() < 1e-9
                && (r.point[1] - 1.5).abs() < 1e-9
                && r.point[2].abs() < 1e-12
        );
        // Snap off: the free work-plane point.
        app.snap_prefs.enabled = false;
        let r = app.snap_at(c, SCREEN, false).unwrap();
        assert_eq!(r.kind, SnapKind::Free);
        assert!((r.point[0] - 0.43).abs() < 1e-6 && (r.point[1] - 1.62).abs() < 1e-6);
        app.apply_pick(PickTarget::OpPoint, r).unwrap();
        // Picking only fills fields: the model is untouched.
        assert_eq!(app.project.model.as_ref().unwrap().fingerprint(), fp);
    }

    #[test]
    fn plane_node_pick_needs_a_node_and_advances() {
        let mut app = app_with(grid_nodes());
        app.open_select_tool(crate::ui::nx::select::SelectTool::ByPlane);
        assert!(app.select_ui.by_plane.is_some());
        let c = screen_of(&app, [2.0, 1.0, 0.0]);
        let r = app.snap_at([c[0] + 2.0, c[1]], SCREEN, true).unwrap();
        let SnapKind::Node(id) = r.kind else {
            panic!("{r:?}")
        };
        app.apply_pick(PickTarget::PlaneNode(1), r).unwrap();
        assert_eq!(
            app.select_ui.by_plane.as_ref().unwrap().nodes[1],
            id.to_string()
        );
        // Empty space: nodes-only snap finds nothing.
        let c = screen_of(&app, [0.5, 0.5, 0.0]);
        assert!(app.snap_at(c, SCREEN, true).is_none());
        assert_eq!(
            PickTarget::PlaneNode(0).next(),
            Some(PickTarget::PlaneNode(1))
        );
        assert_eq!(PickTarget::PlaneNode(2).next(), None);
        assert_eq!(PickTarget::OpVecThenPoint.next(), Some(PickTarget::OpPoint));
    }

    #[test]
    fn previous_view_restores_camera_and_projection_prefs() {
        let mut app = app_with(grid_nodes());
        app.view_prefs.perspective = false;
        app.camera.ortho = true;
        let first = app.camera.state();
        app.snapview.history.observe(first, true);
        app.camera.ortho = false;
        app.camera.orbit(0.5, 0.2);
        app.camera.zoom(0.5);
        app.snapview.history.observe(app.camera.state(), true);
        assert!(
            app.command_is_enabled(crate::ui::commands::Command::SnapView(SvCmd::PreviousView))
        );
        app.execute_sv(SvCmd::PreviousView);
        assert_eq!(app.camera.state(), first);
        assert!(
            !app.view_prefs.perspective,
            "projection toggle follows the restored view"
        );
        assert!(
            !app.command_is_enabled(crate::ui::commands::Command::SnapView(SvCmd::PreviousView))
        );
    }

    #[test]
    fn named_views_saved_with_project_and_old_files_load() {
        let dir = std::env::temp_dir().join(format!("sp-snap-named-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("named.saproject");
        let mut app = app_with(grid_nodes());
        assert!(app.save_to_path(&path));
        assert!(!app.is_dirty());
        // An older-style file: no "views" key at all.
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains("\"views\""));
        app.snapview
            .named
            .save("Top 1", app.camera.state())
            .unwrap();
        assert!(
            app.is_dirty(),
            "a new named view marks the project modified"
        );
        assert!(app.save_to_path(&path));
        assert!(!app.is_dirty());
        let mut b = app_with(EditModel::new());
        b.open_from_path(&path);
        assert_eq!(b.snapview.named, app.snapview.named);
        assert!(!b.is_dirty());
        let v = b.snapview.named.get("Top 1").unwrap().view;
        b.camera.orbit(1.0, 0.0);
        assert!(b.apply_view_state(&v));
        assert_eq!(b.camera.state(), v);
        // New project clears them.
        b.do_new();
        assert!(b.snapview.named.is_empty());
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn crossing_box_selects_intersected_member_and_containing_plate() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(10.0, 0.0, 0.0).unwrap();
        let mid = m.add_member(a, b).unwrap();
        // A big plate 20 … 30 × 0 … 10 and a far node to frame the view.
        let ids: Vec<NodeId> = [[20.0, 0.0], [30.0, 0.0], [30.0, 10.0], [20.0, 10.0]]
            .iter()
            .map(|p| m.add_node(p[0], p[1], 0.0).unwrap())
            .collect();
        m.edit_plates(|d| {
            let id = d.alloc_id();
            d.plates.push(viewport_poc::plate::EditPlate {
                id,
                nodes: ids.iter().map(|n| n.0).collect(),
                thickness: viewport_poc::plate::DEFAULT_THICKNESS,
                material: None,
                kind: viewport_poc::plate::PlateKind::Thin,
            });
        })
        .unwrap();
        let mut app = app_with(m);
        // Box across the member's middle (no end inside).
        let p = screen_of(&app, [4.0, -1.0, 0.0]);
        let q = screen_of(&app, [6.0, 1.0, 0.0]);
        let r = ScreenRegion::Rect(ScreenRect::from_corners(p, q));
        let win = app.region_hits_rule(&r, SCREEN, RegionRule::Window);
        let cross = app.region_hits_rule(&r, SCREEN, RegionRule::Crossing);
        assert!(win.is_empty(), "{win:?}");
        assert_eq!(cross, vec![SelectionState::Member(mid)]);
        // Box entirely inside the plate.
        let p = screen_of(&app, [24.0, 4.0, 0.0]);
        let q = screen_of(&app, [26.0, 6.0, 0.0]);
        let r = ScreenRegion::Rect(ScreenRect::from_corners(p, q));
        assert!(
            app.region_hits_rule(&r, SCREEN, RegionRule::Window)
                .is_empty()
        );
        let cross = app.region_hits_rule(&r, SCREEN, RegionRule::Crossing);
        assert_eq!(cross.len(), 1);
        assert!(matches!(cross[0], SelectionState::Plate(_)));
        // Applying through the app combines like the box.
        app.region_select_rule(&r, SCREEN, CombineMode::Replace, RegionRule::Crossing);
        assert_eq!(app.selected.plate_count(), 1);
        // Drag direction → rule.
        use crate::ui::viewport::box_rule;
        assert_eq!(box_rule(true, 500.0, 100.0), RegionRule::Crossing);
        assert_eq!(box_rule(true, 100.0, 500.0), RegionRule::Window);
        assert_eq!(box_rule(false, 500.0, 100.0), RegionRule::Window);
    }

    #[test]
    fn select_previous_swaps_between_last_two_sets() {
        let mut app = app_with(grid_nodes());
        assert!(
            !app.command_is_enabled(crate::ui::commands::Command::SnapView(
                SvCmd::SelectPrevious
            ))
        );
        app.select_only(SelectionState::Node(NodeId(1)));
        app.select_only(SelectionState::Node(NodeId(2)));
        app.execute_sv(SvCmd::SelectPrevious);
        assert_eq!(app.selected.primary(), SelectionState::Node(NodeId(1)));
        app.execute_sv(SvCmd::SelectPrevious);
        assert_eq!(app.selected.primary(), SelectionState::Node(NodeId(2)));
        // Clearing remembers the cleared set.
        app.clear_selection();
        app.execute_sv(SvCmd::SelectPrevious);
        assert_eq!(app.selected.primary(), SelectionState::Node(NodeId(2)));
    }

    #[test]
    fn snap_settings_persist_and_old_settings_load() {
        let d = viewport_poc::persistence::AppSettings::default();
        let txt = serde_json::to_string(&d).unwrap();
        assert!(!txt.contains("\"snap\""), "defaults are not written");
        let old: viewport_poc::persistence::AppSettings =
            serde_json::from_str("{\"dark_mode\":true}").unwrap();
        assert_eq!(old.snap, SnapPrefs::default());
        assert!(old.view.crossing_by_direction);
        let mut s = d.clone();
        s.snap.grid_dx = 0.5;
        s.snap.midpoint = false;
        s.view.crossing_by_direction = false;
        let back: viewport_poc::persistence::AppSettings =
            serde_json::from_str(&serde_json::to_string(&s).unwrap()).unwrap();
        assert_eq!(back.snap, s.snap);
        assert!(!back.view.crossing_by_direction);
        // The app reads them.
        let app = ViewportApp::new(
            back,
            std::env::temp_dir().join("sp-snap-test-s2.json"),
            None,
        );
        assert_eq!(app.snap_prefs.grid_dx, 0.5);
    }

    #[test]
    fn f9_toggle_and_zoom_window_mode() {
        let mut app = app_with(grid_nodes());
        assert!(app.snap_prefs.enabled);
        app.execute_sv(SvCmd::ToggleSnap);
        assert!(!app.snap_prefs.enabled);
        app.execute_sv(SvCmd::ZoomWindow);
        assert!(app.snapview.modal());
        app.start_pick(PickTarget::OpVec);
        assert!(!app.snapview.zoom_window, "a pick cancels zoom window");
        let ids: std::collections::HashSet<String> = SvCmd::ALL
            .iter()
            .map(|c| crate::ui::commands::Command::SnapView(*c).id())
            .collect();
        assert_eq!(ids.len(), SvCmd::ALL.len());
    }
}
