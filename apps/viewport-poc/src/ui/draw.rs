//! Direct modeling in the viewport (MODELING M1, 2026-12-19).
//!
//! A **modeling / selection mode switch** (M, Ribbon Node/Element ›
//! Direct Modeling, command palette): in modeling mode the left button
//! places points for the active draw tool — **Draw Node** (N), **Draw
//! Beam** (B, two clicks, continuous chain) and **Draw Plate** (P,
//! polygon clicks, click the first point / Enter / right-click to
//! close) — with a rubber-band preview and a length / angle readout.
//! Right-click or Enter finishes the current chain / polygon, Esc
//! cancels it (Esc again returns to selection mode), Backspace removes
//! the last polygon vertex.  Every created entity is exactly one undo
//! step through the shared `commit_edit` lifecycle (camera kept).
//!
//! Points snap with the existing snap system (node / element end-point /
//! mid-point / work-plane axis / point grid / storey grid lines, F9 +
//! status-bar toggles + capture radius) on a **work plane** — XY / XZ /
//! YZ plus a GUI-editable offset (elevation) — instead of the UCS plane
//! dialog picking uses.  A coordinate box accepts exact entries
//! (`x, y, z`, `@dx, dy, dz`, or a length towards the cursor).  New
//! beams / plates take the panel's current default section / material
//! (and plate thickness) on creation.
//!
//! Partial (labelled in the panel): a mid-point snap creates a node at
//! the mid-point without splitting the member; polygons with more than
//! 4 vertices are fan-triangulated (concave outlines are not
//! ear-clipped); no divisions / eccentric / cable types on draw.

use structural_model::modeling::{
    DrawPrefs, WorkPlane, coincident_node, parse_coord_input, plate_pieces, polygon_double_area,
    resolve_coord_input, segment_readout,
};
use structural_model::snap::{SnapKind, SnapResult};
use viewport_poc::app_state::AppMessage;
use viewport_poc::edit_model::{EditModel, NodeId};
use viewport_poc::i18n::{tr, trs};
use viewport_poc::properties::{MaterialId, SectionId};
use viewport_poc::trf;
use viewport_poc::units::Quantity;

use super::nx::p2::{fmt_num, unit_drag};
use super::theme::{self, ViewportPalette};
use crate::ViewportApp;

/// The active draw tool in modeling mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DrawTool {
    /// Click places a node.
    Node,
    /// Two clicks place a beam; the end becomes the next start.
    #[default]
    Beam,
    /// Polygon clicks; close to create plate(s).
    Plate,
}

impl DrawTool {
    pub const ALL: [DrawTool; 3] = [DrawTool::Node, DrawTool::Beam, DrawTool::Plate];

    pub const fn label(self) -> &'static str {
        match self {
            DrawTool::Node => "Draw Node",
            DrawTool::Beam => "Draw Beam",
            DrawTool::Plate => "Draw Plate",
        }
    }

    pub const fn slug(self) -> &'static str {
        match self {
            DrawTool::Node => "modeling.draw_node",
            DrawTool::Beam => "modeling.draw_beam",
            DrawTool::Plate => "modeling.draw_plate",
        }
    }

    pub const fn shortcut(self) -> &'static str {
        match self {
            DrawTool::Node => "N",
            DrawTool::Beam => "B",
            DrawTool::Plate => "P",
        }
    }
}

/// One placed (not yet committed as an entity) draw point: a global
/// position plus the existing node it snapped to, if any.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DrawPoint {
    pub pos: [f64; 3],
    pub node: Option<u32>,
}

/// Direct-modeling state.
#[derive(Debug, Default)]
pub struct DrawUi {
    /// Modeling mode on (off = selection mode, the default).
    pub modeling: bool,
    pub tool: DrawTool,
    /// Persisted work-plane / default-property preferences.
    pub prefs: DrawPrefs,
    /// In-progress points: beam chain start (0–1) or polygon vertices.
    pub points: Vec<DrawPoint>,
    /// Snap result under the cursor (modeling mode only).
    pub hover: Option<SnapResult>,
    /// Coordinate-box text + last error.
    pub coord: String,
    pub coord_error: Option<String>,
    /// Demo hook: fake cursor snap for screenshots (debug only).
    pub demo_hover: Option<SnapResult>,
}

impl DrawUi {
    pub fn new(prefs: DrawPrefs) -> Self {
        Self {
            prefs,
            ..Default::default()
        }
    }

    /// The previous placed point (chain start / last vertex).
    pub fn prev(&self) -> Option<[f64; 3]> {
        self.points.last().map(|p| p.pos)
    }
}

/// Help line while modeling (viewport bottom).
pub fn help_text(app: &ViewportApp) -> Option<String> {
    if !app.draw.modeling {
        return None;
    }
    let tool = tr(app.draw.tool.label());
    Some(match app.draw.tool {
        DrawTool::Node => trf!(
            "Modeling — {tool}: L-click: place node | snap F9 | M / Esc: selection mode",
            "建模模式 — {tool}：左键放置节点 | F9 捕捉开关 | M / Esc：回选择模式",
            tool = tool
        ),
        DrawTool::Beam => trf!(
            "Modeling — {tool}: L-click: place point (chain) | R-click / Enter: finish chain | Esc: cancel | M: selection mode",
            "建模模式 — {tool}：左键放置点（连续链）| 右键 / Enter：结束链 | Esc：取消 | M：回选择模式",
            tool = tool
        ),
        DrawTool::Plate => trf!(
            "Modeling — {tool}: L-click: add vertex | click first point / R-click / Enter: close | Backspace: undo vertex | Esc: cancel",
            "建模模式 — {tool}：左键添加顶点 | 点击首点 / 右键 / Enter：闭合 | Backspace：撤销顶点 | Esc：取消",
            tool = tool
        ),
    })
}

impl ViewportApp {
    /// Enter / leave modeling mode.  Entering cancels the modal
    /// selection tools (polygon / pick / zoom window); leaving drops
    /// any in-progress chain.  With no model, an empty one is created
    /// first (nothing to lose — the dirty guard only applies to an
    /// existing model), so drawing from scratch is one keypress.
    pub(crate) fn set_modeling(&mut self, on: bool) {
        if on == self.draw.modeling {
            return;
        }
        if on {
            if self.edit_locked() {
                self.refuse_if_locked("Modeling mode");
                return;
            }
            if self.project.model.is_none() {
                self.do_new();
            }
            self.select_ui.polygon = None;
            self.snapview.pick = None;
            self.snapview.zoom_window = false;
            self.snapview.zoom_start = None;
            self.quick_edit = None;
            self.boundary_popup = None;
            self.box_select_start = None;
            self.draw.modeling = true;
            self.messages.push(AppMessage::info(trf!(
                "Modeling mode: {} (M: selection mode)",
                "建模模式：{}（M：回选择模式）",
                tr(self.draw.tool.label())
            )));
        } else {
            self.draw.modeling = false;
            self.draw.points.clear();
            self.draw.hover = None;
            self.messages.push(AppMessage::info(tr("Selection mode")));
        }
    }

    pub(crate) fn toggle_modeling(&mut self) {
        self.set_modeling(!self.draw.modeling);
    }

    /// Activate a draw tool (enters modeling mode).
    pub(crate) fn start_draw(&mut self, tool: DrawTool) {
        if self.draw.tool != tool {
            self.draw.points.clear();
        }
        self.draw.tool = tool;
        self.set_modeling(true);
    }

    /// Place one point (mouse click or coordinate-box entry).
    /// `snap` is the resolved cursor point; typed entries pass
    /// `SnapKind::Free` at the exact position.
    pub(crate) fn draw_place(&mut self, snap: SnapResult) {
        if !self.draw.modeling || self.project.model.is_none() {
            return;
        }
        let point = DrawPoint {
            pos: snap.point,
            node: match snap.kind {
                SnapKind::Node(id) => Some(id),
                _ => None,
            },
        };
        match self.draw.tool {
            DrawTool::Node => self.draw_create_node(point),
            DrawTool::Beam => {
                if let Some(start) = self.draw.points.first().copied() {
                    if self.draw_create_beam(start, point) {
                        // Continuous chain: the end is the next start,
                        // now backed by its committed node.
                        let node = self.coincident_id(point.pos);
                        self.draw.points = vec![DrawPoint {
                            pos: point.pos,
                            node,
                        }];
                    }
                    // On failure the start stays, so the user can pick
                    // another end point.
                } else {
                    self.draw.points = vec![point];
                }
            }
            DrawTool::Plate => {
                // Clicking the first vertex again closes the polygon.
                if self.draw.points.len() >= 3 {
                    let first = self.draw.points[0];
                    let closes = (point.node.is_some() && point.node == first.node)
                        || dist(point.pos, first.pos) <= self.draw.prefs.coincident_tol.max(1e-9);
                    if closes {
                        self.draw_close_plate();
                        return;
                    }
                }
                if self
                    .draw
                    .points
                    .last()
                    .is_some_and(|p| dist(p.pos, point.pos) <= self.draw.prefs.coincident_tol)
                {
                    self.messages
                        .push(AppMessage::warning(tr("Same point as the previous vertex")));
                    return;
                }
                self.draw.points.push(point);
            }
        }
    }

    /// Right-click / Enter: finish the chain, or close the polygon.
    pub(crate) fn draw_finish(&mut self) {
        match self.draw.tool {
            DrawTool::Node => {}
            DrawTool::Beam => self.draw.points.clear(),
            DrawTool::Plate => {
                if self.draw.points.len() >= 3 {
                    self.draw_close_plate();
                } else if !self.draw.points.is_empty() {
                    self.messages
                        .push(AppMessage::warning(tr("A plate needs at least 3 points")));
                }
            }
        }
    }

    /// Esc: cancel the in-progress chain / polygon first; with nothing
    /// in progress, leave modeling mode.  Returns true when handled.
    pub(crate) fn draw_cancel(&mut self) -> bool {
        if !self.draw.modeling {
            return false;
        }
        if self.draw.points.is_empty() {
            self.set_modeling(false);
        } else {
            self.draw.points.clear();
        }
        true
    }

    /// Backspace: remove the last polygon vertex / chain start.
    pub(crate) fn draw_backspace(&mut self) {
        self.draw.points.pop();
    }

    /// Apply the coordinate box: exact point, no snap.
    pub(crate) fn draw_apply_coord(&mut self) {
        let text = self.draw.coord.clone();
        let units = self.display_units();
        let factor = units.factor(Quantity::Length);
        let parsed = parse_coord_input(&text).map(|input| {
            // Typed values are in display units; convert to metres.
            use structural_model::modeling::CoordInput as C;
            match input {
                C::Absolute(p) => C::Absolute(p.map(|v| v * factor)),
                C::Relative(d) => C::Relative(d.map(|v| v * factor)),
                C::Length(l) => C::Length(l * factor),
            }
        });
        let point = parsed.and_then(|input| {
            resolve_coord_input(
                input,
                self.draw.prev(),
                self.draw.hover.map(|h| h.point),
                &self.draw.prefs.ucs(),
            )
        });
        match point {
            Ok(pos) => {
                self.draw.coord_error = None;
                self.draw.coord.clear();
                self.draw_place(SnapResult {
                    point: pos,
                    kind: SnapKind::Free,
                });
            }
            Err(e) => {
                self.draw.coord_error = Some(match e.as_str() {
                    "empty coordinate input" => {
                        tr("Enter x, y, z — or @dx, dy, dz — or a length").to_string()
                    }
                    "length must be positive" => tr("Length must be positive").to_string(),
                    "no previous point for a relative entry" => {
                        tr("Place a first point before a relative (@) entry").to_string()
                    }
                    "no previous point for a length entry" => {
                        tr("Place a first point before a length entry").to_string()
                    }
                    "enter x, y, z — or @dx, dy, dz — or a length" => {
                        tr("Enter x, y, z — or @dx, dy, dz — or a length").to_string()
                    }
                    _ => e,
                });
            }
        }
    }

    fn coincident_id(&self, pos: [f64; 3]) -> Option<u32> {
        let model = self.project.model.as_ref()?;
        let nodes: Vec<(u32, [f64; 3])> = model
            .nodes()
            .iter()
            .map(|n| (n.id.0, [n.x, n.y, n.z]))
            .collect();
        coincident_node(pos, &nodes, self.draw.prefs.coincident_tol.max(1e-9))
    }

    /// Resolve a draw point to a node in `candidate`, creating it when
    /// needed (existing snapped node → coincident node → new node).
    fn ensure_node(&self, candidate: &mut EditModel, point: DrawPoint) -> Result<NodeId, String> {
        if let Some(id) = point.node
            && candidate.node(NodeId(id)).is_some()
        {
            return Ok(NodeId(id));
        }
        let nodes: Vec<(u32, [f64; 3])> = candidate
            .nodes()
            .iter()
            .map(|n| (n.id.0, [n.x, n.y, n.z]))
            .collect();
        if let Some(id) =
            coincident_node(point.pos, &nodes, self.draw.prefs.coincident_tol.max(1e-9))
        {
            return Ok(NodeId(id));
        }
        candidate
            .add_node(point.pos[0], point.pos[1], point.pos[2])
            .map_err(|e| e.message())
    }

    /// Validated default section / material for new elements (stale
    /// persisted IDs are ignored, never an error mid-draw).
    fn draw_defaults(&self, model: &EditModel) -> (Option<SectionId>, Option<MaterialId>) {
        let section = self
            .draw
            .prefs
            .section_id
            .map(SectionId)
            .filter(|id| model.section_prop(*id).is_some());
        let material = self
            .draw
            .prefs
            .material_id
            .map(MaterialId)
            .filter(|id| model.material(*id).is_some());
        (section, material)
    }

    fn draw_create_node(&mut self, point: DrawPoint) {
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        if let Some(id) = point.node.filter(|id| model.node(NodeId(*id)).is_some()) {
            self.messages.push(AppMessage::info(trf!(
                "Node N{id} already exists here",
                "此处已有节点 N{id}"
            )));
            return;
        }
        if let Some(id) = self.coincident_id(point.pos) {
            self.messages.push(AppMessage::info(trf!(
                "Node N{id} already exists here",
                "此处已有节点 N{id}"
            )));
            return;
        }
        let mut candidate = model.clone();
        match candidate.add_node(point.pos[0], point.pos[1], point.pos[2]) {
            Ok(id) => {
                if self
                    .commit_edit_keep_camera(candidate, trf!("Draw node N{}", "绘制节点 N{}", id.0))
                {
                    self.messages.push(AppMessage::info(trf!(
                        "Drew node N{}",
                        "已绘制节点 N{}",
                        id.0
                    )));
                }
            }
            Err(e) => self.messages.push(AppMessage::error(e.message())),
        }
    }

    fn draw_create_beam(&mut self, a: DrawPoint, b: DrawPoint) -> bool {
        let Some(model) = self.project.model.as_ref() else {
            return false;
        };
        if dist(a.pos, b.pos) <= self.draw.prefs.coincident_tol.max(1e-12) {
            self.messages
                .push(AppMessage::warning(tr("Beam end points coincide")));
            return false;
        }
        let (section, material) = self.draw_defaults(model);
        let mut candidate = model.clone();
        let created = (|| -> Result<u32, String> {
            let ni = self.ensure_node(&mut candidate, a)?;
            let nj = self.ensure_node(&mut candidate, b)?;
            let mid = candidate.add_member(ni, nj).map_err(|e| e.message())?;
            if section.is_some() || material.is_some() {
                candidate
                    .assign_properties(&[mid], material, section)
                    .map_err(|e| e.message())?;
            }
            Ok(mid.0)
        })();
        match created {
            Ok(id) => {
                if self.commit_edit_keep_camera(candidate, trf!("Draw beam M{}", "绘制梁 M{}", id))
                {
                    self.messages
                        .push(AppMessage::info(trf!("Drew beam M{}", "已绘制梁 M{}", id)));
                    true
                } else {
                    false
                }
            }
            Err(e) => {
                self.messages.push(AppMessage::error(e));
                false
            }
        }
    }

    fn draw_close_plate(&mut self) {
        let points = self.draw.points.clone();
        if points.len() < 3 {
            return;
        }
        let positions: Vec<[f64; 3]> = points.iter().map(|p| p.pos).collect();
        if polygon_double_area(&positions) < 1e-12 {
            self.messages.push(AppMessage::warning(tr(
                "Plate outline is degenerate (collinear points)",
            )));
            return;
        }
        let Some(model) = self.project.model.as_ref() else {
            return;
        };
        let (_, material) = self.draw_defaults(model);
        let thickness = self.draw.prefs.plate_thickness;
        let mut candidate = model.clone();
        let created = (|| -> Result<Vec<u32>, String> {
            let mut ids = Vec::with_capacity(points.len());
            for p in &points {
                ids.push(self.ensure_node(&mut candidate, *p)?);
            }
            // Duplicate nodes after coincidence merging would make a
            // degenerate plate: refuse before touching the model.
            let mut uniq: Vec<u32> = ids.iter().map(|n| n.0).collect();
            uniq.sort_unstable();
            uniq.dedup();
            if uniq.len() != ids.len() {
                return Err(tr("Plate vertices coincide after node merging").to_string());
            }
            let mut plate_ids = Vec::new();
            for piece in plate_pieces(ids.len()) {
                let nodes: Vec<NodeId> = piece.iter().map(|&i| ids[i]).collect();
                plate_ids.push(candidate.add_plate(&nodes).map_err(|e| e.message())?);
            }
            // Default thickness / material on the new plates.
            candidate
                .edit_plates(|d| {
                    for p in d.plates.iter_mut().filter(|p| plate_ids.contains(&p.id)) {
                        p.thickness = thickness;
                        if let Some(m) = material {
                            p.material = Some(m.0);
                        }
                    }
                })
                .map_err(|e| e.message())?;
            Ok(plate_ids)
        })();
        match created {
            Ok(ids) => {
                let label = if ids.len() == 1 {
                    trf!("Draw plate P{}", "绘制板 P{}", ids[0])
                } else {
                    trf!(
                        "Draw plate ({} triangles)",
                        "绘制板（{} 个三角形）",
                        ids.len()
                    )
                };
                if self.commit_edit_keep_camera(candidate, label) {
                    self.draw.points.clear();
                    self.messages.push(AppMessage::info(trf!(
                        "Drew plate ({} element(s))",
                        "已绘制板（{} 个单元）",
                        ids.len()
                    )));
                }
            }
            Err(e) => self.messages.push(AppMessage::error(e)),
        }
    }

    /// Debug screenshot hook: `NX_DRAW_DEMO=node|beam|plate` enters
    /// modeling on a small frame with an in-progress chain / polygon
    /// and a fake cursor snap, so screenshots show the rubber band,
    /// readout and panel without a real mouse.
    #[cfg(debug_assertions)]
    pub(crate) fn apply_draw_demo(&mut self) {
        let Ok(v) = std::env::var("NX_DRAW_DEMO") else {
            return;
        };
        if self.project.model.is_none() {
            self.do_new();
        }
        // Seed a 6 m × 3 m frame corner if the model is empty, through
        // the same draw path a user would take.
        if self
            .project
            .model
            .as_ref()
            .is_some_and(|m| m.n_nodes() == 0)
        {
            self.start_draw(DrawTool::Beam);
            for p in [[0.0, 0.0, 0.0], [6.0, 0.0, 0.0], [6.0, 0.0, 3.0]] {
                self.draw_place(SnapResult {
                    point: p,
                    kind: SnapKind::Grid,
                });
            }
            self.draw_finish();
            self.camera.target = [3.0, 0.0, 1.5];
            self.camera.distance = 14.0;
        }
        match v.as_str() {
            "node" => {
                self.start_draw(DrawTool::Node);
                self.draw.demo_hover = Some(SnapResult {
                    point: [3.0, 2.0, 0.0],
                    kind: SnapKind::Grid,
                });
            }
            "plate" => {
                self.start_draw(DrawTool::Plate);
                for p in [[0.0, 0.0, 0.0], [6.0, 0.0, 0.0], [6.0, 4.0, 0.0]] {
                    self.draw_place(SnapResult {
                        point: p,
                        kind: SnapKind::Grid,
                    });
                }
                self.draw.demo_hover = Some(SnapResult {
                    point: [0.0, 4.0, 0.0],
                    kind: SnapKind::Axis,
                });
            }
            _ => {
                self.start_draw(DrawTool::Beam);
                self.draw_place(SnapResult {
                    point: [6.0, 0.0, 3.0],
                    kind: SnapKind::Node(2),
                });
                self.draw.demo_hover = Some(SnapResult {
                    point: [6.0, 4.0, 3.0],
                    kind: SnapKind::Grid,
                });
            }
        }
        self.start_open = false;
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
}

// ── Viewport input ───────────────────────────────────────────────────────

/// Modeling-mode viewport input, called by the viewport before its own
/// click handling (like snapview's modal tools).  Returns true while
/// modeling owns the left button / Esc / Enter, so selection, box
/// select, quick edit and the context menu stay out of the way.
/// Camera gestures (middle / right drag, wheel) are untouched.
pub fn viewport_input(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    response: &egui::Response,
    rect: egui::Rect,
    gizmo_rect: egui::Rect,
) -> bool {
    if !app.draw.modeling {
        return false;
    }
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let local = |p: egui::Pos2| {
        [
            p.x as f64 - rect.min.x as f64,
            p.y as f64 - rect.min.y as f64,
        ]
    };
    let plane = app.draw.prefs.ucs();
    // Clicks on the floating modeling panel (drawn by main.rs after
    // the dock) must not place points behind it: last frame's panel
    // rect is published in ctx data by `show_panel`.
    let panel_rect = ctx.data(|d| d.get_temp::<egui::Rect>(egui::Id::unique("draw_panel_rect")));
    let over_panel = |p: egui::Pos2| panel_rect.is_some_and(|r| r.contains(p));
    app.draw.hover = app.draw.demo_hover.or_else(|| {
        response
            .hover_pos()
            .filter(|p| !gizmo_rect.contains(*p) && !over_panel(*p))
            .and_then(|p| app.snap_at_plane(local(p), [w, h], false, Some(plane)))
    });
    // Keyboard: only with no text-edit focus (the coordinate box owns
    // Enter / Esc while editing; IME composition is focus too).
    let no_focus = ctx.memory(|m| m.focused().is_none());
    if no_focus {
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            app.draw_cancel();
            return true;
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
            app.draw_finish();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Backspace)) {
            app.draw_backspace();
        }
    }
    if response.secondary_clicked()
        && response
            .interact_pointer_pos()
            .is_some_and(|p| !gizmo_rect.contains(p) && !over_panel(p))
    {
        app.draw_finish();
    } else if response.clicked()
        && let Some(pos) = response.interact_pointer_pos()
        && !gizmo_rect.contains(pos)
        && !over_panel(pos)
    {
        match app.snap_at_plane(local(pos), [w, h], false, Some(plane)) {
            Some(r) => app.draw_place(r),
            None => app.messages.push(AppMessage::warning(tr(
                "No point here: the view is edge-on to the work plane — use node snap or another view",
            ))),
        }
    }
    true
}

// ── Overlay: work plane, rubber band, readout, panel ─────────────────────

/// Draw the work-plane grid / axes, in-progress chain or polygon,
/// rubber band to the snapped cursor and the length / angle readout.
pub fn viewport_overlay(
    app: &ViewportApp,
    rect: egui::Rect,
    painter: &egui::Painter,
    pal: &ViewportPalette,
) {
    if !app.draw.modeling {
        return;
    }
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    let to_screen = |p: [f64; 3]| {
        app.camera
            .project(p, w, h)
            .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
    };
    let ucs = app.draw.prefs.ucs();
    if app.draw.prefs.show_plane {
        // Local grid patch around the plane origin / cursor, spacing =
        // snap grid; axes through the origin in the axis colours.
        let centre = app
            .draw
            .hover
            .map(|r| ucs.to_local(r.point))
            .unwrap_or([0.0; 3]);
        let (dx, dy) = (
            app.snap_prefs.grid_dx.max(1e-6),
            app.snap_prefs.grid_dy.max(1e-6),
        );
        let (cu, cv) = ((centre[0] / dx).round(), (centre[1] / dy).round());
        let n = 6i32;
        let grid_stroke = egui::Stroke::new(1.0_f32, pal.grid);
        for i in -n..=n {
            let u = (cu + i as f64) * dx;
            let v0 = (cv - n as f64) * dy;
            let v1 = (cv + n as f64) * dy;
            if let (Some(a), Some(b)) = (
                to_screen(ucs.to_global([u, v0, 0.0])),
                to_screen(ucs.to_global([u, v1, 0.0])),
            ) {
                painter.line_segment([a, b], grid_stroke);
            }
            let v = (cv + i as f64) * dy;
            let u0 = (cu - n as f64) * dx;
            let u1 = (cu + n as f64) * dx;
            if let (Some(a), Some(b)) = (
                to_screen(ucs.to_global([u0, v, 0.0])),
                to_screen(ucs.to_global([u1, v, 0.0])),
            ) {
                painter.line_segment([a, b], grid_stroke);
            }
        }
        let axis_len = (n as f64) * dx.max(dy);
        let axes = [
            ([axis_len, 0.0, 0.0], pal.axis_x),
            ([0.0, axis_len, 0.0], pal.axis_y),
        ];
        for (end, colour) in axes {
            if let (Some(a), Some(b)) = (
                to_screen(ucs.to_global([0.0, 0.0, 0.0])),
                to_screen(ucs.to_global(end)),
            ) {
                painter.line_segment([a, b], egui::Stroke::new(1.5_f32, colour));
            }
        }
    }
    // In-progress points + segments.
    let accent = pal.selected;
    let pts: Vec<egui::Pos2> = app
        .draw
        .points
        .iter()
        .filter_map(|p| to_screen(p.pos))
        .collect();
    if pts.len() >= 2 {
        painter.add(egui::Shape::line(
            pts.clone(),
            egui::Stroke::new(2.0_f32, accent),
        ));
    }
    for (i, p) in pts.iter().enumerate() {
        let r = if i == 0 && app.draw.tool == DrawTool::Plate {
            5.0
        } else {
            3.5
        };
        painter.circle_filled(*p, r, accent);
        painter.circle_stroke(*p, r, egui::Stroke::new(1.0_f32, pal.bg));
    }
    // Rubber band + readout to the snapped cursor.
    let Some(hover) = app.draw.hover else {
        return;
    };
    let Some(cursor) = to_screen(hover.point) else {
        return;
    };
    // Snap marker (same shapes as dialog picking).
    let stroke = egui::Stroke::new(2.0_f32, accent);
    match hover.kind {
        SnapKind::Node(_) => {
            painter.rect_stroke(
                egui::Rect::from_center_size(cursor, egui::vec2(14.0, 14.0)),
                0.0,
                stroke,
                egui::StrokeKind::Middle,
            );
        }
        SnapKind::Midpoint(_) => {
            let s = 8.0;
            painter.add(egui::Shape::closed_line(
                vec![
                    cursor + egui::vec2(0.0, -s),
                    cursor + egui::vec2(s * 0.87, s * 0.5),
                    cursor + egui::vec2(-s * 0.87, s * 0.5),
                ],
                stroke,
            ));
        }
        SnapKind::Axis => {
            let s = 9.0;
            painter.line_segment(
                [cursor + egui::vec2(-s, -s), cursor + egui::vec2(s, s)],
                stroke,
            );
            painter.line_segment(
                [cursor + egui::vec2(-s, s), cursor + egui::vec2(s, -s)],
                stroke,
            );
        }
        SnapKind::Grid => {
            let s = 8.0;
            painter.line_segment(
                [cursor + egui::vec2(-s, 0.0), cursor + egui::vec2(s, 0.0)],
                stroke,
            );
            painter.line_segment(
                [cursor + egui::vec2(0.0, -s), cursor + egui::vec2(0.0, s)],
                stroke,
            );
        }
        SnapKind::Underlay(_) => {
            // Diamond: underlay endpoint / mid-point / intersection.
            let s = 8.0;
            painter.add(egui::Shape::closed_line(
                vec![
                    cursor + egui::vec2(0.0, -s),
                    cursor + egui::vec2(s, 0.0),
                    cursor + egui::vec2(0.0, s),
                    cursor + egui::vec2(-s, 0.0),
                ],
                stroke,
            ));
        }
        SnapKind::Free => {
            painter.circle_stroke(cursor, 4.0, egui::Stroke::new(1.5_f32, pal.help));
        }
    }
    let units = app.display_units();
    let mut lines = vec![super::nx::snapview::describe(app, &hover)];
    if let Some(prev) = app.draw.prev()
        && let Some(a) = to_screen(prev)
    {
        painter.extend(egui::Shape::dashed_line(
            &[a, cursor],
            egui::Stroke::new(1.5_f32, accent),
            6.0,
            4.0,
        ));
        if app.draw.tool == DrawTool::Plate
            && app.draw.points.len() >= 2
            && let Some(first) = pts.first()
        {
            painter.extend(egui::Shape::dashed_line(
                &[cursor, *first],
                egui::Stroke::new(1.0_f32, pal.help),
                4.0,
                4.0,
            ));
        }
        let (len, angle, d) = segment_readout(prev, hover.point, &ucs);
        let f = |v: f64| fmt_num(units.to_display(Quantity::Length, v));
        lines.push(trf!(
            "L = {} {}  angle = {}°  Δ = ({}, {}, {})",
            "长度 = {} {}  角度 = {}°  Δ = ({}, {}, {})",
            f(len),
            units.label(Quantity::Length),
            fmt_num(angle),
            f(d[0]),
            f(d[1]),
            f(d[2])
        ));
    }
    let font = egui::FontId::proportional(12.0);
    let text = lines.join("\n");
    let galley = painter.layout_no_wrap(text, font, pal.label);
    let mut pos = cursor + egui::vec2(14.0, 12.0);
    if pos.x + galley.size().x > rect.max.x - 4.0 {
        pos.x = cursor.x - 14.0 - galley.size().x;
    }
    if pos.y + galley.size().y > rect.max.y - 4.0 {
        pos.y = cursor.y - 12.0 - galley.size().y;
    }
    let bg = egui::Rect::from_min_size(pos, galley.size()).expand(4.0);
    painter.rect_filled(bg, 3.0, pal.legend_bg);
    painter.rect_stroke(
        bg,
        3.0,
        egui::Stroke::new(1.0_f32, pal.legend_border),
        egui::StrokeKind::Inside,
    );
    painter.galley(pos, galley, pal.label);
}

/// The modeling panel floating at the viewport's top-left: tool switch,
/// work plane + offset, default section / material / plate thickness,
/// snap toggles and the coordinate box.  Every value is GUI-editable
/// with a reset and persisted (backward-compatible settings fields).
pub fn show_panel(app: &mut ViewportApp, ui: &mut egui::Ui, rect: egui::Rect) {
    if !app.draw.modeling {
        return;
    }
    let before_prefs = app.draw.prefs;
    let before_snap = app.snap_prefs;
    let units = app.display_units();
    type IdNames = Vec<(u32, String)>;
    let (sections, materials): (IdNames, IdNames) = match app.project.model.as_ref() {
        Some(m) => (
            m.sections()
                .iter()
                .map(|s| (s.id.0, s.name.clone()))
                .collect(),
            m.materials()
                .iter()
                .map(|s| (s.id.0, s.name.clone()))
                .collect(),
        ),
        None => (Vec::new(), Vec::new()),
    };
    let mut apply_coord = false;
    let mut exit = false;
    let area = egui::Area::new(egui::Id::unique("draw_panel"))
        .fixed_pos(rect.min + egui::vec2(8.0, 8.0))
        .order(egui::Order::Foreground)
        .show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_max_width(300.0);
                ui.horizontal(|ui| {
                    ui.strong(tr("Modeling"));
                    ui.label(theme::small(trf!(
                        "plane {}",
                        "工作平面 {}",
                        app.draw.prefs.plane.short()
                    )));
                    if ui
                        .small_button(tr("Selection mode (M)"))
                        .on_hover_text(tr("Leave modeling mode; selection works as before"))
                        .clicked()
                    {
                        exit = true;
                    }
                });
                ui.horizontal(|ui| {
                    for tool in DrawTool::ALL {
                        let label = format!("{} ({})", tr(tool.label()), tool.shortcut());
                        if ui
                            .add(egui::Button::new(label).selected(app.draw.tool == tool))
                            .clicked()
                            && app.draw.tool != tool
                        {
                            app.draw.tool = tool;
                            app.draw.points.clear();
                        }
                    }
                });
                egui::Grid::new("draw_grid")
                    .num_columns(3)
                    .spacing([8.0, 4.0])
                    .show(ui, |ui| {
                        ui.label(tr("Work plane"));
                        ui.horizontal(|ui| {
                            for plane in WorkPlane::ALL {
                                if ui
                                    .add(
                                        egui::Button::new(plane.short())
                                            .selected(app.draw.prefs.plane == plane)
                                            .small(),
                                    )
                                    .on_hover_text(trs(plane.label()))
                                    .clicked()
                                {
                                    app.draw.prefs.plane = plane;
                                }
                            }
                        });
                        if theme::reset_button(ui, app.draw.prefs.plane != WorkPlane::Xy) {
                            app.draw.prefs.plane = WorkPlane::Xy;
                        }
                        ui.end_row();
                        ui.label(tr("Plane offset"));
                        ui.add(
                            unit_drag(&mut app.draw.prefs.offset, units, Quantity::Length)
                                .range(-1e6..=1e6)
                                .speed(0.05 * units.factor(Quantity::Length)),
                        )
                        .on_hover_text(tr(
                            "Elevation for XY; Y position for XZ; X position for YZ",
                        ));
                        if theme::reset_button(ui, app.draw.prefs.offset != 0.0) {
                            app.draw.prefs.offset = 0.0;
                        }
                        ui.end_row();
                        ui.label(tr("Default section"));
                        let sec_text = app
                            .draw
                            .prefs
                            .section_id
                            .and_then(|id| {
                                sections
                                    .iter()
                                    .find(|(i, _)| *i == id)
                                    .map(|(_, n)| format!("{id}: {n}"))
                            })
                            .unwrap_or_else(|| tr("Model default").to_string());
                        egui::ComboBox::from_id_salt("draw_section")
                            .selected_text(sec_text)
                            .width(150.0)
                            .show_ui(ui, |ui| {
                                if ui
                                    .selectable_label(
                                        app.draw.prefs.section_id.is_none(),
                                        tr("Model default"),
                                    )
                                    .clicked()
                                {
                                    app.draw.prefs.section_id = None;
                                }
                                for (id, name) in &sections {
                                    if ui
                                        .selectable_label(
                                            app.draw.prefs.section_id == Some(*id),
                                            format!("{id}: {name}"),
                                        )
                                        .clicked()
                                    {
                                        app.draw.prefs.section_id = Some(*id);
                                    }
                                }
                            });
                        if theme::reset_button(ui, app.draw.prefs.section_id.is_some()) {
                            app.draw.prefs.section_id = None;
                        }
                        ui.end_row();
                        ui.label(tr("Default material"));
                        let mat_text = app
                            .draw
                            .prefs
                            .material_id
                            .and_then(|id| {
                                materials
                                    .iter()
                                    .find(|(i, _)| *i == id)
                                    .map(|(_, n)| format!("{id}: {n}"))
                            })
                            .unwrap_or_else(|| tr("Model default").to_string());
                        egui::ComboBox::from_id_salt("draw_material")
                            .selected_text(mat_text)
                            .width(150.0)
                            .show_ui(ui, |ui| {
                                if ui
                                    .selectable_label(
                                        app.draw.prefs.material_id.is_none(),
                                        tr("Model default"),
                                    )
                                    .clicked()
                                {
                                    app.draw.prefs.material_id = None;
                                }
                                for (id, name) in &materials {
                                    if ui
                                        .selectable_label(
                                            app.draw.prefs.material_id == Some(*id),
                                            format!("{id}: {name}"),
                                        )
                                        .clicked()
                                    {
                                        app.draw.prefs.material_id = Some(*id);
                                    }
                                }
                            });
                        if theme::reset_button(ui, app.draw.prefs.material_id.is_some()) {
                            app.draw.prefs.material_id = None;
                        }
                        ui.end_row();
                        ui.label(tr("Plate thickness"));
                        ui.add(
                            unit_drag(
                                &mut app.draw.prefs.plate_thickness,
                                units,
                                Quantity::Length,
                            )
                            .range(1e-6..=10.0)
                            .speed(0.005 * units.factor(Quantity::Length)),
                        );
                        if theme::reset_button(
                            ui,
                            app.draw.prefs.plate_thickness
                                != DrawPrefs::default().plate_thickness,
                        ) {
                            app.draw.prefs.plate_thickness =
                                DrawPrefs::default().plate_thickness;
                        }
                        ui.end_row();
                        ui.label(tr("Coincident tol."));
                        ui.add(
                            unit_drag(
                                &mut app.draw.prefs.coincident_tol,
                                units,
                                Quantity::Length,
                            )
                            .range(0.0..=1.0)
                            .speed(0.0001 * units.factor(Quantity::Length)),
                        )
                        .on_hover_text(tr(
                            "A drawn point this close to an existing node reuses it",
                        ));
                        if theme::reset_button(
                            ui,
                            app.draw.prefs.coincident_tol
                                != DrawPrefs::DEFAULT_COINCIDENT_TOL,
                        ) {
                            app.draw.prefs.coincident_tol = DrawPrefs::DEFAULT_COINCIDENT_TOL;
                        }
                        ui.end_row();
                    });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut app.draw.prefs.show_plane, tr("Plane grid"));
                    ui.checkbox(&mut app.snap_prefs.enabled, tr("Snap (F9)"));
                    if ui.small_button(tr("Snap Settings")).clicked() {
                        app.snapview.snap_dialog = true;
                    }
                });
                ui.horizontal(|ui| {
                    let r = ui.add(
                        egui::TextEdit::singleline(&mut app.draw.coord)
                            .desired_width(180.0)
                            .hint_text(tr("x, y, z | @dx, dy, dz | length")),
                    );
                    if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                        apply_coord = true;
                    }
                    if ui.button(tr("Place")).clicked() {
                        apply_coord = true;
                    }
                });
                if let Some(e) = &app.draw.coord_error {
                    ui.colored_label(ui.visuals().error_fg_color, e.clone());
                }
                ui.label(
                    theme::small(tr(
                        "Partial: mid-point snap does not split the member; polygons over 4 points are fan-triangulated.",
                    ))
                    .color(ui.visuals().weak_text_color()),
                );
            });
        });
    ui.ctx()
        .data_mut(|d| d.insert_temp(egui::Id::unique("draw_panel_rect"), area.response.rect));
    app.draw.prefs = app.draw.prefs.sanitized();
    if app.draw.prefs != before_prefs || app.snap_prefs != before_snap {
        app.persist_settings();
    }
    if apply_coord {
        app.draw_apply_coord();
    }
    if exit {
        app.set_modeling(false);
    }
}

/// Debug demo entry (called from `main.rs` with the other demos).
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    app.apply_draw_demo();
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence;

    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        )
    }

    fn snap_at(p: [f64; 3]) -> SnapResult {
        SnapResult {
            point: p,
            kind: SnapKind::Grid,
        }
    }

    #[test]
    fn mode_switch_creates_empty_model_and_cancels() {
        let mut app = empty_app();
        assert!(!app.draw.modeling);
        app.toggle_modeling();
        assert!(app.draw.modeling);
        assert!(app.project.model.is_some(), "empty model created");
        // Esc with nothing in progress leaves modeling mode.
        assert!(app.draw_cancel());
        assert!(!app.draw.modeling);
        // Esc with a chain start cancels only the chain.
        app.start_draw(DrawTool::Beam);
        app.draw_place(snap_at([0.0, 0.0, 0.0]));
        assert_eq!(app.draw.points.len(), 1);
        assert!(app.draw_cancel());
        assert!(app.draw.modeling && app.draw.points.is_empty());
    }

    #[test]
    fn draw_node_beam_chain_and_undo_per_entity() {
        let mut app = empty_app();
        app.start_draw(DrawTool::Node);
        app.draw_place(snap_at([0.0, 0.0, 0.0]));
        // Same point again: no duplicate node.
        app.draw_place(snap_at([0.0, 0.0, 0.0]));
        assert_eq!(app.project.model.as_ref().unwrap().n_nodes(), 1);
        app.start_draw(DrawTool::Beam);
        app.draw_place(snap_at([0.0, 0.0, 0.0])); // reuses node 1
        app.draw_place(snap_at([4.0, 0.0, 0.0])); // beam 1, chain continues
        app.draw_place(snap_at([4.0, 0.0, 3.0])); // beam 2
        {
            let m = app.project.model.as_ref().unwrap();
            assert_eq!(m.n_nodes(), 3);
            assert_eq!(m.n_members(), 2);
        }
        app.draw_finish();
        assert!(app.draw.points.is_empty());
        // One undo removes exactly the last beam (and its new node).
        app.do_undo();
        {
            let m = app.project.model.as_ref().unwrap();
            assert_eq!(m.n_members(), 1);
            assert_eq!(m.n_nodes(), 2);
        }
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 0);
        app.do_redo();
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 1);
        // Duplicate beam is refused and the chain start survives.
        app.draw_place(snap_at([0.0, 0.0, 0.0]));
        app.draw_place(snap_at([4.0, 0.0, 0.0]));
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 1);
        assert_eq!(app.draw.points.len(), 1);
    }

    #[test]
    fn draw_plate_polygon_close_and_fan() {
        let mut app = empty_app();
        app.start_draw(DrawTool::Plate);
        for p in [
            [0.0, 0.0, 0.0],
            [4.0, 0.0, 0.0],
            [4.0, 3.0, 0.0],
            [0.0, 3.0, 0.0],
        ] {
            app.draw_place(snap_at(p));
        }
        app.draw_finish(); // Enter closes: one quad plate.
        {
            let m = app.project.model.as_ref().unwrap();
            assert_eq!(m.plates().plates.len(), 1);
            assert_eq!(m.plates().plates[0].nodes.len(), 4);
            assert_eq!(
                m.plates().plates[0].thickness,
                app.draw.prefs.plate_thickness
            );
        }
        // Pentagon: fan of 3 triangles, closed by clicking the first point.
        for p in [
            [10.0, 0.0, 0.0],
            [14.0, 0.0, 0.0],
            [15.0, 2.0, 0.0],
            [12.0, 4.0, 0.0],
            [10.0, 2.0, 0.0],
        ] {
            app.draw_place(snap_at(p));
        }
        app.draw_place(snap_at([10.0, 0.0, 0.0]));
        assert_eq!(app.project.model.as_ref().unwrap().plates().plates.len(), 4);
        assert!(app.draw.points.is_empty());
        // One undo removes the whole pentagon.
        app.do_undo();
        assert_eq!(app.project.model.as_ref().unwrap().plates().plates.len(), 1);
        // Collinear outline refused, points kept for correction.
        for p in [[0.0, 10.0, 0.0], [1.0, 10.0, 0.0], [2.0, 10.0, 0.0]] {
            app.draw_place(snap_at(p));
        }
        app.draw_finish();
        assert_eq!(app.project.model.as_ref().unwrap().plates().plates.len(), 1);
        assert_eq!(app.draw.points.len(), 3);
        app.draw_backspace();
        assert_eq!(app.draw.points.len(), 2);
    }

    #[test]
    fn coord_box_absolute_relative_length() {
        let mut app = empty_app();
        app.start_draw(DrawTool::Beam);
        app.draw.coord = "1, 2, 0".into();
        app.draw_apply_coord();
        assert_eq!(app.draw.points[0].pos, [1.0, 2.0, 0.0]);
        app.draw.coord = "@3, 0, 0".into();
        app.draw_apply_coord();
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 1);
        // Length towards the cursor (+Z here).
        app.draw.hover = Some(snap_at([4.0, 2.0, 5.0]));
        app.draw.coord = "2".into();
        app.draw_apply_coord();
        let m = app.project.model.as_ref().unwrap();
        assert_eq!(m.n_members(), 2);
        let top = m.nodes().iter().map(|n| n.z).fold(0.0f64, f64::max);
        assert!((top - 2.0).abs() < 1e-12);
        // Bad input: error shown, nothing placed.
        app.draw.coord = "x,y".into();
        app.draw_apply_coord();
        assert!(app.draw.coord_error.is_some());
    }

    #[test]
    fn default_section_material_assigned_on_create() {
        let mut app = empty_app();
        app.toggle_modeling();
        // Seed a material + section through the model API.
        let mut candidate = app.project.model.as_ref().unwrap().clone();
        let mat = candidate
            .add_material(viewport_poc::properties::MaterialProp::user(
                MaterialId(0),
                "TestSteel",
                210e9,
                0.3,
                7850.0,
            ))
            .unwrap();
        let sec = candidate
            .add_section(
                "TestSec",
                viewport_poc::properties::SectionShape::Value(
                    viewport_poc::properties::ValueSection::default(),
                ),
            )
            .unwrap();
        assert!(app.commit_edit_keep_camera(candidate, "seed"));
        app.draw.prefs.material_id = Some(mat.0);
        app.draw.prefs.section_id = Some(sec.0);
        app.start_draw(DrawTool::Beam);
        app.draw_place(snap_at([0.0, 0.0, 0.0]));
        app.draw_place(snap_at([5.0, 0.0, 0.0]));
        let m = app.project.model.as_ref().unwrap();
        let member = &m.members()[0];
        assert_eq!(member.material, Some(mat));
        assert_eq!(member.section_id, Some(sec));
        // Stale IDs are ignored, not an error.
        app.draw.prefs.material_id = Some(999);
        app.draw.prefs.section_id = Some(999);
        app.draw_place(snap_at([5.0, 5.0, 0.0]));
        assert_eq!(app.project.model.as_ref().unwrap().n_members(), 2);
    }

    /// Every literal passed to `tr` here has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("draw.rs");
        let mut missing = Vec::new();
        for (i, _) in src.match_indices("tr(\"") {
            if i > 0
                && (src.as_bytes()[i - 1].is_ascii_alphanumeric() || src.as_bytes()[i - 1] == b'_')
            {
                continue;
            }
            let rest = &src[i + 4..];
            let mut end = None;
            let bytes = rest.as_bytes();
            let mut j = 0;
            while j < bytes.len() {
                if bytes[j] == b'\\' {
                    j += 2;
                    continue;
                }
                if bytes[j] == b'"' {
                    end = Some(j);
                    break;
                }
                j += 1;
            }
            let Some(end) = end else { continue };
            let lit_owned = rest[..end].replace("\\n", "\n").replace("\\\"", "\"");
            if lit_owned.chars().any(|c| c.is_ascii_alphabetic())
                && viewport_poc::i18n::zh(&lit_owned).is_none()
            {
                missing.push(lit_owned);
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
