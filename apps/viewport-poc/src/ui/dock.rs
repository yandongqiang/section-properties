//! Dockable workspace (GUI optimisation round, item 3) built on `egui_dock`.
//!
//! The area between the ribbon and the status line is one [`DockArea`] whose
//! tabs are the former fixed panes:
//!
//! | [`Pane`]      | content                                         |
//! |---------------|-------------------------------------------------|
//! | `Workspace`   | viewport / analysis / results (not closable)    |
//! | `Tree`        | Civil NX Tree Menu ([`super::tree`])            |
//! | `Inspector`   | right panel ([`super::inspector`])              |
//! | `Output`      | Problems / Solver Log / History ([`super::status`]) |
//! | `Table`       | Civil NX Table window ([`super::nx::panes`])    |
//! | `Dialogs`     | host for docked tool dialogs (see below)        |
//!
//! Every tab except `Workspace` can be dragged to another split, stacked,
//! closed, or torn off into a floating window.  The layout is persisted under
//! the additive `"dock"` key of the settings file and restored on launch; a
//! missing / unreadable key falls back to [`default_state`].  `View ▸ Reset
//! layout` (and the command palette) restores the default.
//!
//! The existing collapse flags (`left_panel_collapsed`, `inspector_collapsed`,
//! `bottom_dock_collapsed`, Ctrl+I / Ctrl+M, the title-bar toggles and each
//! pane's Hide button) stay the single source of truth for visibility:
//! [`DockUi::sync`] removes / re-inserts tabs to match them every frame, and
//! closing a tab with its × sets the matching flag.
//!
//! # Docked dialogs
//!
//! The tool dialogs are ~20 independent `egui::Window`s.  Rather than
//! rewriting each one as a tab, a dialog opts in with
//! [`DockableWindow::dockable`] just before `.show()`.  When `View ▸ Dock
//! dialogs` is on, the open dialogs are listed in the `Dialogs` pane and the
//! selected one is drawn frameless *over* that pane's rect (recorded on the
//! previous frame); the others are parked off-screen until selected.  When
//! the pane is not visible (another tab of its leaf is active) all docked
//! dialogs are parked; when the option is off (or the pane is closed) they
//! float as before.

use egui::{Id, Rect, WidgetText};
use egui_dock::tab_viewer::OnCloseResponse;
use egui_dock::{DockArea, DockState, NodeIndex, SurfaceIndex, TabViewer};
use serde::{Deserialize, Serialize};

use super::status::BottomTab;
use crate::ViewportApp;
use viewport_poc::i18n::tr;

/// One dockable pane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Pane {
    Workspace,
    Tree,
    Inspector,
    Output,
    Table,
    Dialogs,
    /// AI assistant pane (AI round 1; not in the default layout —
    /// inserted next to the Inspector when toggled on).
    AiAssistant,
}

impl Pane {
    /// Tab title (English source; translated at display time).
    pub const fn title(self) -> &'static str {
        match self {
            Pane::Workspace => "Workspace",
            Pane::Tree => "Tree Menu",
            Pane::Inspector => "Properties",
            Pane::Output => "Output",
            Pane::Table => "Table",
            Pane::Dialogs => "Dialogs",
            Pane::AiAssistant => "AI Assistant",
        }
    }
}

/// The default arrangement: tree left, inspector right, Output + Table
/// stacked under the workspace.
pub fn default_state() -> DockState<Pane> {
    let mut s = DockState::new(vec![Pane::Workspace]);
    let t = s.main_surface_mut();
    // `split_left`: the new (left) node gets `fraction`; `split_right` /
    // `split_below`: the old node keeps `fraction`.
    let [ws, _tree] = t.split_left(NodeIndex::root(), 0.17, vec![Pane::Tree]);
    let [ws, _insp] = t.split_right(ws, 0.78, vec![Pane::Inspector]);
    let [_ws, _out] = t.split_below(ws, 0.68, vec![Pane::Output, Pane::Table]);
    s
}

/// Settings-file key of the persisted layout.
const SETTINGS_KEY: &str = "dock";

/// Persisted form (versioned so a future layout change can discard old data).
#[derive(Serialize, Deserialize)]
struct Persisted {
    version: u32,
    state: DockState<Pane>,
    #[serde(default)]
    dock_dialogs: bool,
    #[serde(default)]
    table_closed: bool,
}
const LAYOUT_VERSION: u32 = 1;

/// egui_dock serialises its cached layout rects, which start as
/// `Rect::NOTHING` (±∞) and come out of serde_json as `null`.  The rects are
/// recomputed every frame, so any `{x: null, y: null}` position is restored
/// as `0.0` before deserialising.
fn sanitize(v: serde_json::Value) -> serde_json::Value {
    use serde_json::Value;
    match v {
        Value::Object(mut map) => {
            let is_pos = map.len() == 2 && map.contains_key("x") && map.contains_key("y");
            for (_, child) in map.iter_mut() {
                let c = std::mem::take(child);
                *child = if is_pos && c.is_null() {
                    Value::from(0.0)
                } else {
                    sanitize(c)
                };
            }
            Value::Object(map)
        }
        Value::Array(a) => Value::Array(a.into_iter().map(sanitize).collect()),
        other => other,
    }
}

/// Dock state owned by the app.
pub struct DockUi {
    pub state: DockState<Pane>,
    /// The Table pane was closed with its × (re-opened when a table is
    /// requested, e.g. Tree Menu ▸ Tables).
    pub table_closed: bool,
    /// `View ▸ Dock dialogs`.
    pub dock_dialogs: bool,
    last_bottom_tab: Option<BottomTab>,
    last_saved: String,
}

impl Default for DockUi {
    fn default() -> Self {
        Self {
            state: default_state(),
            table_closed: false,
            dock_dialogs: false,
            last_bottom_tab: None,
            last_saved: String::new(),
        }
    }
}

impl DockUi {
    /// Restore from the settings file (absent / invalid → default layout,
    /// with a message for the invalid case).
    pub fn load(path: &std::path::Path) -> (Self, Option<String>) {
        let mut ui = Self::default();
        let Some(value) = crate::persistence::read_settings_key(path, SETTINGS_KEY) else {
            return (ui, None);
        };
        match serde_json::from_value::<Persisted>(sanitize(value)) {
            Ok(p)
                if p.version == LAYOUT_VERSION && p.state.find_tab(&Pane::Workspace).is_some() =>
            {
                ui.state = p.state;
                ui.dock_dialogs = p.dock_dialogs;
                ui.table_closed = p.table_closed;
                ui.last_saved = ui.serialized();
                (ui, None)
            }
            Ok(_) => (ui, None),
            Err(e) => (
                ui,
                Some(viewport_poc::trf!(
                    "Dock layout could not be restored ({e}); using the default layout.",
                    "无法恢复停靠布局（{e}）；使用默认布局。"
                )),
            ),
        }
    }

    fn serialized(&self) -> String {
        serde_json::to_string(&Persisted {
            version: LAYOUT_VERSION,
            state: self.state.clone(),
            dock_dialogs: self.dock_dialogs,
            table_closed: self.table_closed,
        })
        .unwrap_or_default()
    }

    /// Persist when the layout changed since the last save.  Returns the
    /// error text of a failed write (recorded as saved either way, so a
    /// permanently failing save does not retry every frame).
    pub fn save_if_changed(&mut self, path: &std::path::Path) -> Option<String> {
        let now = self.serialized();
        if now == self.last_saved {
            return None;
        }
        self.last_saved = now.clone();
        let value: serde_json::Value = serde_json::from_str(&now).ok()?;
        crate::persistence::save_settings_key(path, SETTINGS_KEY, value)
            .err()
            .map(|e| e.to_string())
    }

    fn has(&self, pane: Pane) -> bool {
        self.state.find_tab(&pane).is_some()
    }

    fn remove(&mut self, pane: Pane) {
        while let Some(path) = self.state.find_tab(&pane) {
            self.state.remove_tab(path);
        }
    }

    fn focus(&mut self, pane: Pane) {
        if let Some(path) = self.state.find_tab(&pane) {
            let _ = self.state.set_active_tab(path);
        }
    }

    /// Insert `pane` at its default place relative to the workspace (or
    /// next to its sibling when that is open).
    fn insert(&mut self, pane: Pane) {
        let sibling = match pane {
            Pane::Output => Some(Pane::Table),
            Pane::Table => Some(Pane::Output),
            Pane::Dialogs => Some(Pane::Inspector),
            Pane::AiAssistant => Some(Pane::Inspector),
            _ => None,
        };
        if let Some(sib) = sibling
            && let Some(path) = self.state.find_tab(&sib)
            && let Ok(leaf) = self.state.leaf_mut(path.node_path())
        {
            leaf.append_tab(pane);
            return;
        }
        let Some((ws, _)) = self.state.find_main_surface_tab(&Pane::Workspace) else {
            self.state = default_state();
            return;
        };
        let t = &mut self.state[SurfaceIndex::main()];
        match pane {
            Pane::Tree => {
                t.split_left(ws, 0.17, vec![pane]);
            }
            Pane::Inspector | Pane::Dialogs | Pane::AiAssistant => {
                t.split_right(ws, 0.78, vec![pane]);
            }
            Pane::Output | Pane::Table => {
                t.split_below(ws, 0.68, vec![pane]);
            }
            Pane::Workspace => {}
        }
    }

    /// Make the tab set match the app's visibility flags.
    pub fn sync(&mut self, app_flags: Flags, ctx: &egui::Context) {
        // A table request (Tree Menu ▸ Tables, demos, …) re-opens and focuses
        // the Table pane.
        let table_requested = app_flags.bottom_tab == BottomTab::Table
            && self.last_bottom_tab != Some(BottomTab::Table);
        self.last_bottom_tab = Some(app_flags.bottom_tab);
        if table_requested {
            self.table_closed = false;
        }
        let host = DialogHost::load(ctx);
        let table_closed = self.table_closed;
        let dock_dialogs = self.dock_dialogs;
        let want = |p: Pane| match p {
            Pane::Workspace => true,
            Pane::Tree => !app_flags.tree_collapsed,
            Pane::Inspector => !app_flags.inspector_collapsed,
            Pane::Output => !app_flags.dock_collapsed,
            Pane::Table => !app_flags.dock_collapsed && !table_closed,
            // Every dockable dialog is drawn before the dock area, so this
            // pass's list is already complete here.
            Pane::Dialogs => dock_dialogs && !host.seen_now.is_empty(),
            Pane::AiAssistant => app_flags.ai_open,
        };
        for p in [
            Pane::Workspace,
            Pane::Tree,
            Pane::Inspector,
            Pane::Output,
            Pane::Table,
            Pane::Dialogs,
            Pane::AiAssistant,
        ] {
            match (want(p), self.has(p)) {
                (true, false) => self.insert(p),
                (false, true) => self.remove(p),
                _ => {}
            }
        }
        if table_requested && self.has(Pane::Table) {
            self.focus(Pane::Table);
        }
        // Publish the docking switch for `DockableWindow::dockable`.
        let mut host = host;
        host.docked = self.dock_dialogs && self.has(Pane::Dialogs);
        host.store(ctx);
    }

    /// Back to the default layout (all panes visible).
    pub fn reset(&mut self) {
        let dock_dialogs = self.dock_dialogs;
        *self = Self {
            last_saved: std::mem::take(&mut self.last_saved),
            ..Self::default()
        };
        self.dock_dialogs = dock_dialogs;
    }
}

/// The app's visibility flags, copied out before the dock borrows the app.
#[derive(Clone, Copy)]
pub struct Flags {
    pub tree_collapsed: bool,
    pub inspector_collapsed: bool,
    pub dock_collapsed: bool,
    pub bottom_tab: BottomTab,
    pub ai_open: bool,
}

impl Flags {
    pub fn of(app: &ViewportApp) -> Self {
        Self {
            tree_collapsed: app.left_panel_collapsed,
            inspector_collapsed: app.inspector_collapsed,
            dock_collapsed: app.bottom_dock_collapsed,
            bottom_tab: app.bottom_tab,
            ai_open: app.ai.open,
        }
    }
}

/// Draw the dock area into `ui` (the root central region).
pub fn show(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let ctx = ui.ctx().clone();
    let mut dock = std::mem::take(&mut app.dock);
    dock.sync(Flags::of(app), &ctx);
    let mut viewer = Viewer {
        app,
        closed: Vec::new(),
    };
    let mut style = egui_dock::Style::from_egui(ui.style().as_ref());
    style.tab_bar.height = super::theme::ROW_HEIGHT + 4.0;
    DockArea::new(&mut dock.state)
        .id(Id::unique("workspace_dock"))
        .style(style)
        .show_leaf_collapse_buttons(false)
        .show_leaf_close_all_buttons(false)
        .show_inside(ui, &mut viewer);
    let closed = std::mem::take(&mut viewer.closed);
    for p in closed {
        match p {
            Pane::Tree => app.left_panel_collapsed = true,
            Pane::Inspector => app.inspector_collapsed = true,
            Pane::Output => app.bottom_dock_collapsed = true,
            Pane::Table => dock.table_closed = true,
            Pane::Dialogs => dock.dock_dialogs = false,
            Pane::AiAssistant => app.ai.open = false,
            Pane::Workspace => {}
        }
    }
    // A Workspace tab must always exist (it cannot be closed or floated, but
    // guard against a corrupt restored layout).
    if dock.state.find_tab(&Pane::Workspace).is_none() {
        dock.state = default_state();
    }
    if let Some(e) = dock.save_if_changed(&app.settings_path) {
        app.messages
            .push(viewport_poc::app_state::AppMessage::warning(
                viewport_poc::trf!("Could not save dock layout: {e}", "无法保存停靠布局：{e}"),
            ));
    }
    app.dock = dock;
}

struct Viewer<'a> {
    app: &'a mut ViewportApp,
    closed: Vec<Pane>,
}

impl TabViewer for Viewer<'_> {
    type Tab = Pane;

    fn id(&mut self, tab: &mut Pane) -> Id {
        Id::unique(("dock_pane", *tab))
    }

    fn title(&mut self, tab: &mut Pane) -> WidgetText {
        tr(tab.title()).into()
    }

    fn ui(&mut self, ui: &mut egui::Ui, tab: &mut Pane) {
        let app = &mut *self.app;
        match tab {
            Pane::Workspace => super::workspace::show_center_workspace(app, ui),
            Pane::Tree => super::tree::show_model_tree(app, ui),
            Pane::Inspector => super::inspector::show_inspector(app, ui),
            Pane::Output => super::status::show_output_dock(app, ui),
            Pane::Table => super::nx::panes::table_view(app, ui),
            Pane::Dialogs => dialogs_pane(ui),
            Pane::AiAssistant => super::ai::show_panel(app, ui),
        }
    }

    fn is_closeable(&self, tab: &Pane) -> bool {
        *tab != Pane::Workspace
    }

    fn on_close(&mut self, tab: &mut Pane) -> OnCloseResponse {
        self.closed.push(*tab);
        OnCloseResponse::Close
    }

    fn allowed_in_windows(&self, tab: &mut Pane) -> bool {
        *tab != Pane::Workspace
    }

    fn scroll_bars(&self, _tab: &Pane) -> [bool; 2] {
        // Every pane manages its own scrolling (the virtualised tables need
        // a bounded height).
        [false, false]
    }
}

// ── Docked dialogs ───────────────────────────────────────────────────────

/// Cross-frame dialog-hosting state, kept in egui's temp data so the dialog
/// code (which only has `&Context`) can read it.
#[derive(Clone, Default)]
struct DialogHost {
    /// Docking is on and the Dialogs pane exists.
    docked: bool,
    /// The Dialogs pane body rect and the frame it was recorded on.
    rect: Option<(Rect, u64)>,
    /// Selected dialog.
    active: Option<Id>,
    /// Dialogs that called `dockable` on the previous / current pass.
    seen_prev: Vec<(Id, String)>,
    seen_now: Vec<(Id, String)>,
    /// Where each docked dialog drew itself this pass (`Some(rect)` for the
    /// selected one, `None` when parked) — the pane compares this with the
    /// rect / selection it settles on and discards the pass on a mismatch,
    /// so a docked dialog never shows one frame late (polish round, item 6).
    placed: Vec<(Id, Option<Rect>)>,
    /// egui pass number (not frame number: a discarded pass re-runs within
    /// the same frame and must see the pane's fresh rect).
    frame: u64,
}

impl DialogHost {
    fn key() -> Id {
        Id::unique("dock_dialog_host")
    }

    fn load(ctx: &egui::Context) -> Self {
        let mut h: Self = ctx.data(|d| d.get_temp(Self::key())).unwrap_or_default();
        let frame = ctx.cumulative_pass_nr();
        if h.frame != frame {
            h.seen_prev = std::mem::take(&mut h.seen_now);
            h.placed.clear();
            h.frame = frame;
        }
        h
    }

    fn store(self, ctx: &egui::Context) {
        ctx.data_mut(|d| d.insert_temp(Self::key(), self));
    }
}

/// Widest a floating tool dialog may grow (points) — the wide step of
/// the design-language dialog widths (`ui::theme`).
pub const DIALOG_MAX_WIDTH: f32 = super::theme::DIALOG_WIDTH_WIDE;

/// Opt-in docking for a tool dialog window (see the module docs).
pub trait DockableWindow: Sized {
    /// Apply docking to this window; call right before `.open()/.show()`.
    fn dockable(self, ctx: &egui::Context, id: Id, title: impl std::fmt::Display) -> Self;

    /// `show` with the dialog body inside a vertical scroll area capped to
    /// the window height (the window itself still sizes to its content —
    /// egui's built-in window scroll would pin it to a fixed height).
    fn show_scrolled<R>(
        self,
        ctx: &egui::Context,
        add_contents: impl FnOnce(&mut egui::Ui) -> R,
    ) -> Option<egui::InnerResponse<Option<R>>> {
        self.show_scrolled_with(ctx, false, add_contents)
    }

    /// [`show_scrolled`](Self::show_scrolled) for a dialog that only
    /// *views* the model / results (Query, influence lines, mode shapes…):
    /// it stays interactive while a background job locks editing.
    fn show_scrolled_ro<R>(
        self,
        ctx: &egui::Context,
        add_contents: impl FnOnce(&mut egui::Ui) -> R,
    ) -> Option<egui::InnerResponse<Option<R>>> {
        self.show_scrolled_with(ctx, true, add_contents)
    }

    /// Shared body: an editing dialog is drawn disabled (greyed, lock
    /// banner + tooltip) while a job runs; scrolling and the title-bar close
    /// button keep working.
    fn show_scrolled_with<R>(
        self,
        ctx: &egui::Context,
        read_only: bool,
        add_contents: impl FnOnce(&mut egui::Ui) -> R,
    ) -> Option<egui::InnerResponse<Option<R>>> {
        self.show_scrolled_footer(ctx, read_only, add_contents, None::<fn(&mut egui::Ui)>)
    }

    /// [`show_scrolled`](Self::show_scrolled) with an optional fixed footer
    /// (the OK / Apply / Close row) drawn *below* the scroll area, so the
    /// buttons stay visible however long the body is (UI-leftovers round:
    /// the PSC parameters and Section dialogs hid their buttons below the
    /// fold).  The scroll height is budgeted against the window / docked
    /// pane height minus the footer, and a docked dialog narrower than its
    /// content gets a horizontal scroll bar instead of a clipped right edge.
    fn show_scrolled_footer<R>(
        self,
        ctx: &egui::Context,
        read_only: bool,
        add_contents: impl FnOnce(&mut egui::Ui) -> R,
        footer: Option<impl FnOnce(&mut egui::Ui)>,
    ) -> Option<egui::InnerResponse<Option<R>>>;
}

/// Height reserved for a dialog footer row (separator + one button row).
const FOOTER_HEIGHT: f32 = 34.0;

/// Scroll-body height for a dialog: the floating budget (screen − 190:
/// title bar + frame under the window's max height) limited by the space
/// actually left in the window / docked pane, minus the footer.
fn scroll_budget(screen_h: f32, avail_h: f32, footer: bool) -> f32 {
    let mut h = (screen_h - 190.0).max(180.0);
    if avail_h.is_finite() && avail_h > 60.0 {
        h = h.min(avail_h);
    }
    if footer {
        h -= FOOTER_HEIGHT;
    }
    h.max(60.0)
}

impl DockableWindow for egui::Window<'_> {
    fn show_scrolled_footer<R>(
        self,
        ctx: &egui::Context,
        read_only: bool,
        add_contents: impl FnOnce(&mut egui::Ui) -> R,
        footer: Option<impl FnOnce(&mut egui::Ui)>,
    ) -> Option<egui::InnerResponse<Option<R>>> {
        let locked = !read_only && super::jobs::is_locked(ctx);
        let host = DialogHost::load(ctx);
        let docked = host.docked;
        // Inner width of the docked pane (window = pane − 12, frame margin 6
        // per side): the scroll area must not be wider than this, or egui
        // lays it out at the content width and the window just clips it.
        let pane_w = host
            .rect
            .filter(|_| docked)
            .map(|(r, _)| (r.width() - 24.0).max(80.0));
        let screen_h = ctx.content_rect().height();
        self.show(ctx, |ui| {
            if let Some(w) = pane_w {
                ui.set_max_width(w);
                // Solid (non-floating) bars in a docked pane so the
                // horizontal one is obvious when the dialog is wider.
                ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
            }
            if locked {
                super::jobs::lock_banner(ui);
            }
            let max_h = scroll_budget(screen_h, ui.available_height(), footer.is_some());
            // Docked: the pane fixes the width, so content wider than the
            // pane scrolls horizontally instead of being clipped.  Floating
            // dialogs size to their content (capped at DIALOG_MAX_WIDTH).
            let area = if docked {
                // Bars always shown: egui's floating bars only appear on
                // hover, so the horizontal one went unnoticed in a pane.
                egui::ScrollArea::both()
                    .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysVisible)
            } else {
                egui::ScrollArea::vertical()
            };
            let out = area
                .max_height(max_h)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    let r = super::jobs::locked_scope(ui, locked, add_contents);
                    // Dialog sweep probe: body content cut at the right edge.
                    #[cfg(debug_assertions)]
                    if super::sweep::active() {
                        super::sweep::note_overflow(ui.min_rect().right() - ui.clip_rect().right());
                    }
                    r
                });
            // Sweep probe (floating): content wider than the visible body.
            #[cfg(debug_assertions)]
            if super::sweep::active() && !docked {
                super::sweep::note_overflow(out.content_size.x - out.inner_rect.width());
            }
            if let Some(footer) = footer {
                ui.separator();
                super::jobs::locked_scope(ui, locked, footer);
            }
            out.inner
        })
    }

    fn dockable(self, ctx: &egui::Context, id: Id, title: impl std::fmt::Display) -> Self {
        let mut host = DialogHost::load(ctx);
        if !host.seen_now.iter().any(|(i, _)| *i == id) {
            host.seen_now.push((id, title.to_string()));
        }
        let frame = host.frame;
        let docked = host.docked;
        let active = host
            .active
            .filter(|a| {
                host.seen_prev
                    .iter()
                    .chain(&host.seen_now)
                    .any(|(i, _)| i == a)
            })
            .or_else(|| host.seen_prev.first().map(|(i, _)| *i))
            .unwrap_or(id);
        let rect = host.rect.filter(|(_, f)| *f + 1 >= frame).map(|(r, _)| r);
        if docked {
            let used = if active == id { rect } else { None };
            host.placed.push((id, used));
        }
        host.store(ctx);
        if !docked {
            // Item 5 (dialog layout pass): a floating tool dialog never
            // outgrows the window — width capped, height capped below the
            // ribbon with a vertical scroll bar instead of running off the
            // bottom edge (or needing a horizontal scroll).
            let screen = ctx.content_rect();
            return self
                .max_width((screen.width() - 40.0).clamp(320.0, DIALOG_MAX_WIDTH))
                .max_height((screen.height() - 150.0).max(220.0))
                // egui's default window height (420) would otherwise cap the
                // scroll area; non-resizable windows still shrink to content.
                .default_height((screen.height() - 150.0).max(220.0));
        }
        match rect {
            Some(r) if active == id => {
                let fill = ctx.global_style().visuals.panel_fill;
                self.title_bar(false)
                    .collapsible(false)
                    .resizable(false)
                    .movable(false)
                    .constrain(false)
                    .anchor(egui::Align2::LEFT_TOP, r.min.to_vec2())
                    .fixed_size(r.size() - egui::vec2(12.0, 12.0))
                    .frame(egui::Frame::NONE.fill(fill).inner_margin(6))
            }
            // Not selected, or the pane is hidden behind another tab: park.
            _ => self
                .title_bar(false)
                .constrain(false)
                .interactable(false)
                .anchor(egui::Align2::LEFT_TOP, egui::vec2(-20_000.0, -20_000.0)),
        }
    }
}

/// Body of the Dialogs pane: a selector strip; the selected dialog draws
/// itself over the remaining rect.
fn dialogs_pane(ui: &mut egui::Ui) {
    let ctx = ui.ctx().clone();
    let mut host = DialogHost::load(&ctx);
    // This pass's dialogs (all drawn before the dock area).
    let list = if host.seen_now.is_empty() {
        host.seen_prev.clone()
    } else {
        host.seen_now.clone()
    };
    ui.horizontal_wrapped(|ui| {
        for (id, title) in &list {
            let sel = host
                .active
                .map_or(list.first().map(|(i, _)| i) == Some(id), |a| a == *id);
            if ui
                .add(egui::Button::selectable(sel, title.as_str()))
                .clicked()
            {
                host.active = Some(*id);
            }
        }
    });
    ui.separator();
    if list.is_empty() {
        ui.label(super::theme::small(tr("(no open dialog)")));
    }
    let rect = ui.available_rect_before_wrap();
    // Settle the selection explicitly so the dialogs agree with the pane.
    let active = host
        .active
        .filter(|a| list.iter().any(|(i, _)| i == a))
        .or_else(|| list.first().map(|(i, _)| *i));
    host.active = active;
    host.rect = Some((rect, host.frame));
    let stale = docked_layout_stale(&host.placed, active, rect);
    host.store(&ctx);
    if stale {
        // The dialogs were drawn before this pane (they live outside the
        // dock area) with last pass's rect / selection: re-run the pass
        // instead of painting them one frame late.
        ctx.request_discard("docked dialog layout");
    }
    ui.allocate_rect(rect, egui::Sense::hover());
}

/// Whether any docked dialog drew itself this pass somewhere other than
/// where the pane now wants it (selected one at `rect`, others parked).
fn docked_layout_stale(placed: &[(Id, Option<Rect>)], active: Option<Id>, rect: Rect) -> bool {
    placed
        .iter()
        .any(|(id, used)| match (Some(*id) == active, used) {
            (true, None) => true,
            (true, Some(u)) => {
                (u.min - rect.min).length() > 0.5 || (u.max - rect.max).length() > 0.5
            }
            (false, Some(_)) => true,
            (false, None) => false,
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_layout_has_every_main_pane_once() {
        let s = default_state();
        for p in [
            Pane::Workspace,
            Pane::Tree,
            Pane::Inspector,
            Pane::Output,
            Pane::Table,
        ] {
            assert_eq!(
                s.iter_all_tabs().filter(|(_, t)| **t == p).count(),
                1,
                "{p:?}"
            );
        }
        assert!(s.find_tab(&Pane::Dialogs).is_none());
    }

    #[test]
    fn layout_round_trips_through_json() {
        let mut d = DockUi::default();
        d.remove(Pane::Tree);
        d.dock_dialogs = true;
        let json = d.serialized();
        let p: Persisted =
            serde_json::from_value(sanitize(serde_json::from_str(&json).unwrap())).unwrap();
        assert!(p.state.find_tab(&Pane::Tree).is_none());
        assert!(p.state.find_tab(&Pane::Workspace).is_some());
        assert!(p.dock_dialogs);
    }

    #[test]
    fn sync_follows_the_collapse_flags_and_reinserts() {
        let ctx = egui::Context::default();
        let mut d = DockUi::default();
        let mut f = Flags {
            tree_collapsed: true,
            inspector_collapsed: true,
            dock_collapsed: true,
            bottom_tab: BottomTab::Problems,
            ai_open: false,
        };
        d.sync(f, &ctx);
        for p in [Pane::Tree, Pane::Inspector, Pane::Output, Pane::Table] {
            assert!(!d.has(p), "{p:?} hidden");
        }
        f = Flags {
            tree_collapsed: false,
            inspector_collapsed: false,
            dock_collapsed: false,
            bottom_tab: BottomTab::Problems,
            ai_open: false,
        };
        d.sync(f, &ctx);
        for p in [Pane::Tree, Pane::Inspector, Pane::Output, Pane::Table] {
            assert!(d.has(p), "{p:?} re-inserted");
        }
        // AI pane (AI round 1): absent by default, follows its flag.
        assert!(!d.has(Pane::AiAssistant));
        f.ai_open = true;
        d.sync(f, &ctx);
        assert!(d.has(Pane::AiAssistant));
        f.ai_open = false;
        d.sync(f, &ctx);
        assert!(!d.has(Pane::AiAssistant));
    }

    #[test]
    fn table_request_reopens_a_closed_table() {
        let ctx = egui::Context::default();
        let mut d = DockUi::default();
        let mut f = Flags {
            tree_collapsed: false,
            inspector_collapsed: false,
            dock_collapsed: false,
            bottom_tab: BottomTab::Problems,
            ai_open: false,
        };
        d.table_closed = true;
        d.sync(f, &ctx);
        assert!(!d.has(Pane::Table));
        f.bottom_tab = BottomTab::Table;
        d.sync(f, &ctx);
        assert!(d.has(Pane::Table));
        assert!(!d.table_closed);
    }

    #[test]
    fn missing_or_invalid_settings_fall_back_to_default() {
        let path = std::env::temp_dir().join("test_dock_layout_fallback.json");
        std::fs::write(&path, r#"{"dock": {"version": 1, "state": 5}}"#).unwrap();
        let (d, warn) = DockUi::load(&path);
        assert!(warn.is_some());
        assert!(d.has(Pane::Workspace) && d.has(Pane::Tree));
        std::fs::write(&path, r#"{"dark_mode": true}"#).unwrap();
        let (_, warn) = DockUi::load(&path);
        assert!(warn.is_none());
        let _ = std::fs::remove_file(&path);
    }
}

#[cfg(test)]
mod docked_dialog_tests {
    use super::*;

    /// One app frame: dialogs first (as in `main.rs`), then the dock area
    /// with the Dialogs pane; returns the window rect of the last pass.
    fn frame(ctx: &egui::Context, open: &[&str], pane_w: f32) -> Vec<Rect> {
        let mut rects = Vec::new();
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1280.0, 800.0),
            )),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            rects.clear();
            let ctx = root.ctx().clone();
            let mut h = DialogHost::load(&ctx);
            h.docked = true;
            h.store(&ctx);
            for name in open {
                let id = Id::unique(("dock_test", *name));
                let r = egui::Window::new(*name)
                    .id(id)
                    .dockable(&ctx, id, name)
                    .show(&ctx, |ui| ui.label("body"));
                rects.push(r.map(|r| r.response.rect).unwrap_or(Rect::NOTHING));
            }
            egui::Panel::right(Id::unique("dock_test_pane"))
                .exact_size(pane_w)
                .resizable(false)
                .show(root, dialogs_pane);
        }));
        rects
    }

    fn pane_rect(ctx: &egui::Context) -> Rect {
        DialogHost::load(ctx).rect.expect("pane drew").0
    }

    /// Polish round, item 6: a docked dialog lands in the pane on the very
    /// frame it opens, and follows a pane resize on the same frame — no
    /// one-frame lag (the pass is discarded and re-run instead).
    #[test]
    fn docked_dialog_follows_the_pane_without_a_frame_of_lag() {
        let ctx = egui::Context::default();
        let r = frame(&ctx, &["A"], 400.0);
        let p = pane_rect(&ctx);
        assert!(
            (r[0].min - p.min).length() < 1.0,
            "opens in place: {:?} vs {:?}",
            r[0],
            p
        );
        // Pane resized: the dialog follows within the same frame.
        let r = frame(&ctx, &["A"], 300.0);
        let p2 = pane_rect(&ctx);
        assert!((p2.min.x - p.min.x).abs() > 50.0, "pane moved");
        assert!(
            (r[0].min - p2.min).length() < 1.0,
            "follows resize: {:?} vs {:?}",
            r[0],
            p2
        );
        // A second dialog opens: the first stays selected, the second parks.
        let r = frame(&ctx, &["A", "B"], 300.0);
        assert!((r[0].min - p2.min).length() < 1.0);
        assert!(r[1].min.x < -1000.0, "unselected dialog parked: {:?}", r[1]);
        // Steady state: no discard requested.
        frame(&ctx, &["A", "B"], 300.0);
        let host = DialogHost::load(&ctx);
        assert!(!docked_layout_stale(
            &host.placed,
            host.active,
            pane_rect(&ctx)
        ));
    }
}

#[cfg(test)]
mod dialog_size_tests {
    use super::DockableWindow;

    fn window_height(n_lines: usize) -> f32 {
        let ctx = egui::Context::default();
        let mut h = 0.0;
        for _ in 0..12 {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1600.0, 900.0),
                )),
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                let ctx = root.ctx().clone();
                let r = egui::Window::new("t")
                    .id(egui::Id::unique("size_test"))
                    .resizable(false)
                    .anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0))
                    .dockable(&ctx, egui::Id::unique("size_test"), "t")
                    .show_scrolled(&ctx, |ui| {
                        for i in 0..n_lines {
                            ui.label(format!("line {i}"));
                        }
                    });
                h = r.map(|r| r.response.rect.height()).unwrap_or(0.0);
            }));
        }
        h
    }

    /// Floating dialogs size to their content up to the cap below the
    /// ribbon (long ones scroll instead of running off-screen).
    #[test]
    fn floating_dialog_height_follows_content_up_to_the_cap() {
        let short = window_height(3);
        let long = window_height(200);
        assert!(short < 200.0, "short dialog {short}");
        assert!(long > 600.0 && long <= 900.0 - 110.0, "long dialog {long}");
    }
}
