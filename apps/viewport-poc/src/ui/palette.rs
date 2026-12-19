//! Command Palette (Phase 159-A; GUI round G1 enhancements) — opened
//! with **Ctrl+Shift+P**.
//!
//! G1: pinyin-initial search for Chinese commands (`yxfx` → 运行分析）,
//! favourite commands (★, persisted) and recently used commands (both
//! shown first on an empty query), and per-row Ribbon location
//! (`Tab › Panel`), shortcut and implemented/partial badge.
//!
//! A modal overlay with a single search field: fuzzy/substring matching over
//! each [`Command`]'s label + category + id (see [`commands::search`]), results
//! ordered by match quality.
//!
//! # Keyboard model
//!
//! * `\u{2191}` / `\u{2193}` (with or without Ctrl) — move the highlight
//! * `Tab` / `Shift+Tab` — next / previous result
//! * `Enter` — execute the highlighted command and close the palette
//! * `Esc` — close without running anything
//! * Mouse: hover highlights, click executes (enabled rows only)
//!
//! The search field keeps egui's widget focus for as long as the palette is
//! open (a focus-lock [`EventFilter`](egui::EventFilter) stops Tab / arrows /
//! Escape from moving focus away), which also suppresses the app's global
//! shortcuts — the palette is fully modal.
//!
//! Disabled commands are **listed**, dimmed and suffixed `(unavailable)`, with
//! the reason from
//! [`command_disabled_reason`](ViewportApp::command_disabled_reason) on hover;
//! they cannot be executed.

use egui;

use super::commands::{self, Command};
use super::theme;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::trf;

/// Row height of one result (points).
const ROW_HEIGHT: f32 = 24.0;
/// Maximum number of results shown before scrolling.
const MAX_VISIBLE_ROWS: usize = 10;
/// Height of the search field row (points).
const SEARCH_HEIGHT: f32 = 30.0;
/// Distance of the palette box from the top of the window (points).
const TOP_OFFSET: f32 = 96.0;
/// Height of a section header （收藏 / 最近使用 / 全部命令）.
const HEADER_HEIGHT: f32 = 18.0;
/// Height of the hint footer under the results.
const FOOTER_HEIGHT: f32 = 18.0;

/// Palette UI state — kept in memory only (never persisted).
#[derive(Debug, Clone, Default)]
pub struct PaletteState {
    /// Whether the palette is open.
    open: bool,
    /// Current search query.
    query: String,
    /// Index of the highlighted result (into `commands::search(&query)`).
    selected: usize,
    /// Focus the search field on the next drawn frame (set when opening).
    focus_pending: bool,
    /// Id of the search widget from the last drawn frame (for focus release).
    search_id: Option<egui::Id>,
}

impl PaletteState {
    /// Whether the palette is currently open.
    pub fn is_open(&self) -> bool {
        self.open
    }
}

/// Open the palette, or close it when already open (resets query + highlight).
pub fn toggle(app: &mut ViewportApp) {
    let opening = !app.palette.is_open();
    app.palette.open = opening;
    app.palette.query.clear();
    app.palette.selected = 0;
    app.palette.focus_pending = opening;
}

/// Open the palette with a preset query (debug screenshot hook
/// `NX_PALETTE=<query>`; also handy for tests).
#[cfg_attr(not(debug_assertions), allow(dead_code))]
pub fn open_with_query(app: &mut ViewportApp, query: &str) {
    app.palette.open = true;
    app.palette.query = query.to_string();
    app.palette.selected = 0;
    app.palette.focus_pending = true;
}

/// Close the palette and release the search field's focus.
fn close(app: &mut ViewportApp, ctx: &egui::Context) {
    let search_id = app.palette.search_id.take();
    app.palette.open = false;
    app.palette.query.clear();
    app.palette.selected = 0;
    app.palette.focus_pending = false;
    if let Some(id) = search_id {
        ctx.memory_mut(|m| m.surrender_focus(id));
    }
}

/// Move the highlight by `delta`, wrapping around the result list.
fn move_selection(app: &mut ViewportApp, len: usize, delta: isize) {
    if len == 0 {
        app.palette.selected = 0;
        return;
    }
    let next = (app.palette.selected as isize + delta).rem_euclid(len as isize);
    app.palette.selected = next as usize;
}

/// Draw the palette for one frame.  No-op (and zero cost) when closed.
pub fn show(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.palette.open {
        return;
    }

    // ── Ranked results for the current query ───────────────────────────
    // G1: favourites / recent first on an empty query, pinyin-initial
    // matching otherwise (see `commands::search_ranked`).
    let results = commands::search_ranked(
        &app.palette.query,
        &app.nav.favorite_commands,
        &app.nav.recent_commands,
    );
    // Section boundaries for the empty-query list （收藏 / 最近使用 / 全部）.
    let (fav_count, recent_count) = if app.palette.query.trim().is_empty() {
        let fav = app
            .nav
            .favorite_commands
            .iter()
            .filter(|id| Command::by_id(id).is_some())
            .count();
        let recent = app
            .nav
            .recent_commands
            .iter()
            .filter(|id| Command::by_id(id).is_some() && !app.nav.favorite_commands.contains(id))
            .count();
        (fav, recent)
    } else {
        (0, 0)
    };
    if app.palette.selected >= results.len() {
        app.palette.selected = results.len().saturating_sub(1);
    }

    // ── Keyboard (handled before drawing so the frame shows the move) ───
    let mut close_requested = false;
    let mut enter_command: Option<Command> = None;
    // G4: Enter/Escape confirming/cancelling an IME composition in the
    // search field must not execute/close the palette.
    let ime = super::theme::ime_active(ctx);
    ctx.input(|i| {
        if !ime && i.key_pressed(egui::Key::Escape) {
            close_requested = true;
        }
        if i.key_pressed(egui::Key::ArrowDown) {
            move_selection(app, results.len(), 1);
        }
        if i.key_pressed(egui::Key::ArrowUp) {
            move_selection(app, results.len(), -1);
        }
        if i.key_pressed(egui::Key::Tab) {
            move_selection(app, results.len(), if i.modifiers.shift { -1 } else { 1 });
        }
        if !ime && i.key_pressed(egui::Key::Enter) {
            enter_command = results.get(app.palette.selected).copied();
        }
    });

    // ── Layout: one full-screen layer holding the dim + the palette box ─
    let screen = ctx.content_rect();
    let width = (screen.width() * 0.5).clamp(420.0, 640.0);
    let rows = results.len().min(MAX_VISIBLE_ROWS);
    let headers = usize::from(fav_count > 0)
        + usize::from(recent_count > 0)
        + usize::from(fav_count + recent_count > 0);
    let list_h = rows as f32 * ROW_HEIGHT + headers as f32 * HEADER_HEIGHT + 8.0;
    let box_h = SEARCH_HEIGHT + list_h + FOOTER_HEIGHT + 16.0;
    let box_rect = egui::Rect::from_min_size(
        egui::pos2(
            screen.center().x - width * 0.5,
            (screen.min.y + TOP_OFFSET).min(screen.max.y - box_h),
        ),
        egui::vec2(width, box_h),
    );

    let mut search_id: Option<egui::Id> = None;
    let mut row_clicked: Option<Command> = None;
    let area = egui::Area::new(egui::Id::unique("command_palette"))
        .order(egui::Order::Foreground)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            // Dim the whole window; a click on the dim area closes the palette.
            let backdrop = ui.allocate_response(screen.size(), egui::Sense::click());
            ui.painter()
                .rect_filled(screen, 0.0, theme::scrim(app.dark_mode));

            ui.scope_builder(egui::UiBuilder::new().max_rect(box_rect), |ui| {
                egui::Frame::window(ui.style()).show(ui, |ui| {
                    ui.set_width(width);
                    // ── Search field ──
                    let resp = ui.add(
                        egui::TextEdit::singleline(&mut app.palette.query)
                            .hint_text(trf!(
                                "Type a command, or pinyin initials (yxfx)…",
                                "输入命令，或拼音首字母（如 yxfx）…"
                            ))
                            .frame(egui::Frame::NONE),
                    );
                    if app.palette.focus_pending {
                        resp.request_focus();
                        app.palette.focus_pending = false;
                    }
                    search_id = Some(resp.id);
                    // Modal focus: Tab / arrows / Escape act on the palette
                    // instead of moving egui's widget focus away.
                    let filter = egui::EventFilter {
                        tab: true,
                        horizontal_arrows: false,
                        vertical_arrows: true,
                        escape: true,
                    };
                    ctx.memory_mut(|m| m.set_focus_lock_filter(resp.id, filter));
                    ui.separator();
                    // ── Results ──
                    egui::ScrollArea::vertical()
                        .max_height(list_h)
                        .show(ui, |ui| {
                            ui.set_width(width);
                            if results.is_empty() {
                                ui.label(egui::RichText::new(tr("No matching commands")).weak());
                            }
                            for (i, &cmd) in results.iter().enumerate() {
                                if i == 0 && fav_count > 0 {
                                    section_header(ui, trf!("Favourites", "收藏"));
                                }
                                if i == fav_count && recent_count > 0 {
                                    section_header(ui, trf!("Recent", "最近使用"));
                                }
                                if i == fav_count + recent_count && fav_count + recent_count > 0 {
                                    section_header(ui, trf!("All commands", "全部命令"));
                                }
                                if let Some(clicked) = row(ui, app, i, cmd) {
                                    row_clicked = Some(clicked);
                                }
                            }
                        });
                    ui.separator();
                    ui.label(
                        theme::small(trf!(
                            "↑↓ select · Enter run · ★ favourite · Esc close",
                            "↑↓ 选择 · Enter 执行 · ★ 收藏 · Esc 关闭"
                        ))
                        .color(ui.visuals().weak_text_color()),
                    );
                });
            });
            backdrop
        });
    app.palette.search_id = search_id;

    // A click on the dimmed area outside the palette box closes it (clicks on
    // the box itself are handled by its widgets and never reach the backdrop).
    let outside_click = area.inner.clicked()
        && ctx
            .input(|i| i.pointer.interact_pos())
            .is_none_or(|p| !box_rect.contains(p));

    // Enter (or a row click) executes the highlighted command — only when it
    // is enabled; disabled rows are inert by design.
    let mut did_run = false;
    if let Some(cmd) = enter_command.or(row_clicked)
        && app.command_is_enabled(cmd)
    {
        app.execute_command(cmd, ctx);
        did_run = true;
    }

    if close_requested || did_run || outside_click {
        close(app, ctx);
    }
}

/// Section header above the 收藏 / 最近使用 / 全部命令 groups.
fn section_header(ui: &mut egui::Ui, title: String) {
    ui.allocate_ui_with_layout(
        egui::vec2(ui.available_width(), HEADER_HEIGHT),
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.label(
                theme::small(title)
                    .strong()
                    .color(ui.visuals().weak_text_color()),
            );
        },
    );
}

/// Draw one result row; returns the command when it was clicked (enabled rows
/// only — disabled rows are inert).  The ★ toggle stars/unstars the command
/// (persisted) without executing it.
fn row(ui: &mut egui::Ui, app: &mut ViewportApp, index: usize, cmd: Command) -> Option<Command> {
    let enabled = app.command_is_enabled(cmd);
    let reason = app.command_disabled_reason(cmd);
    let selected = index == app.palette.selected;

    let (rect, mut resp) = ui.allocate_exact_size(
        egui::vec2(ui.available_width(), ROW_HEIGHT),
        egui::Sense::click(),
    );
    if resp.hovered() {
        app.palette.selected = index;
    }

    // Highlight the keyboard selection, or the hovered row.
    let visuals = ui.visuals().clone();
    let bg = if selected {
        visuals.selection.bg_fill
    } else if resp.hovered() {
        visuals.widgets.hovered.bg_fill
    } else {
        egui::Color32::TRANSPARENT
    };
    if bg != egui::Color32::TRANSPARENT {
        ui.painter()
            .rect_filled(rect, egui::CornerRadius::same(4), bg);
    }

    // Label (dimmed + marked when unavailable) with the category · shortcut
    // right-aligned.
    let label_color = if enabled {
        visuals.text_color()
    } else {
        visuals.weak_text_color()
    };
    let meta_color = visuals.weak_text_color().gamma_multiply(0.8);
    let inner = rect.shrink2(egui::vec2(8.0, 0.0));
    let mut child = ui.new_child(
        egui::UiBuilder::new()
            .max_rect(inner)
            .layout(egui::Layout::left_to_right(egui::Align::Center)),
    );
    // ★ favourite toggle (G1): persisted immediately, never executes.
    let favorite = app.nav.is_favorite(&cmd.id());
    let star = if favorite { "\u{2605}" } else { "\u{2606}" };
    let star_resp = child
        .add(
            egui::Button::new(egui::RichText::new(star).color(if favorite {
                theme::STALE_C
            } else {
                meta_color
            }))
            .frame(false),
        )
        .on_hover_text(if favorite {
            trf!("Remove from favourites", "取消收藏")
        } else {
            trf!("Add to favourites", "收藏命令")
        });
    if star_resp.clicked() {
        app.nav.toggle_favorite(&cmd.id());
        app.persist_settings();
    }
    let mut text = cmd.label();
    if !enabled {
        text.push_str(&trf!("  (unavailable)", "（不可用）"));
    }
    child.label(egui::RichText::new(text).color(label_color));
    child.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        if let Some(shortcut) = cmd.shortcut() {
            ui.label(theme::small(shortcut).color(meta_color));
            ui.label(theme::small("\u{b7}").color(meta_color));
        }
        // Ribbon location + implemented/partial badge (G1); commands with
        // no Ribbon entry fall back to their workflow stage.
        let meta = match super::nx::registry::command_location(cmd) {
            Some((tab, panel, status)) => {
                let badge = match status {
                    super::nx::registry::Status::Done => trf!("implemented", "已实现"),
                    super::nx::registry::Status::Partial => trf!("partial", "部分"),
                    super::nx::registry::Status::Todo => trf!("placeholder", "占位"),
                };
                format!(
                    "{} \u{203a} {} \u{b7} {}",
                    viewport_poc::i18n::tr(tab),
                    viewport_poc::i18n::tr(panel),
                    badge
                )
            }
            None => viewport_poc::i18n::tr(cmd.workflow_stage().label()).to_string(),
        };
        ui.label(theme::small(meta).color(meta_color));
    });

    // Explanation for disabled rows; a compact hint for enabled ones.
    resp = match reason {
        Some(reason) => {
            resp.on_hover_text(trf!("Unavailable \u{2014} {reason}", "不可用 — {reason}"))
        }
        None => resp.on_hover_text(format!(
            "{} \u{b7} {} \u{b7} {}",
            viewport_poc::i18n::tr(cmd.category().label()),
            cmd.id(),
            cmd.pinyin_initials()
        )),
    };

    if resp.clicked() && enabled && !star_resp.clicked() {
        return Some(cmd);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::display::ResultViewMode;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    /// An app with no model (for the disabled-command paths).
    fn empty_app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("viewport-poc-unused-settings.json"),
            None,
        )
    }

    /// An app holding one 4 m beam with a live scene.
    fn beam_app() -> ViewportApp {
        let mut app = empty_app();
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_node(4.0, 0.0, 0.0).unwrap();
        app.project.load_model("test".to_string(), m);
        app.rebuild_scene();
        app
    }

    fn key(key: egui::Key, modifiers: egui::Modifiers) -> egui::Event {
        egui::Event::Key {
            key,
            physical_key: Some(key),
            pressed: true,
            repeat: false,
            modifiers,
        }
    }

    fn text(s: &str) -> egui::Event {
        egui::Event::Text(s.to_owned())
    }

    /// Run one headless frame of the palette with the given input events.
    fn frame(app: &mut ViewportApp, ctx: &egui::Context, events: Vec<egui::Event>) {
        frame_mod(app, ctx, events, egui::Modifiers::default())
    }

    /// Like [`frame`], with an explicit integration-level modifier state
    /// (egui derives `i.modifiers` from `RawInput.modifiers`, exactly like
    /// the real windowing integration does).
    fn frame_mod(
        app: &mut ViewportApp,
        ctx: &egui::Context,
        events: Vec<egui::Event>,
        modifiers: egui::Modifiers,
    ) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1200.0, 800.0),
            )),
            // egui 0.38: modifiers are carried by a `ModifiersChanged` event.
            events: std::iter::once(egui::Event::ModifiersChanged(modifiers))
                .chain(events)
                .collect(),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            let ctx = &root.ctx().clone();
            show(app, ctx);
        }));
    }

    #[test]
    fn palette_opens_via_command_and_draws_headlessly() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        assert!(app.palette.is_open());
        // Two frames: the first requests focus, the second exercises the
        // focus-lock filter path.  Must not panic.
        frame(&mut app, &ctx, vec![]);
        frame(&mut app, &ctx, vec![]);
        assert!(app.palette.is_open());
    }

    #[test]
    fn palette_typing_narrows_results_and_enter_executes() {
        let _g = crate::ui::LANG_TEST_LOCK
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let mut app = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        frame(&mut app, &ctx, vec![]);
        // Type "tog": the ranked list starts with "Toggle Cut-Face Cap" and
        // "Toggle Deformed Shape" (label-prefix matches, then label order).
        frame(&mut app, &ctx, vec![text("tog")]);
        frame(&mut app, &ctx, vec![]);
        let results = commands::search("tog");
        assert_eq!(results[0].label(), "Toggle Cut-Face Cap");
        assert_eq!(results[1].label(), "Toggle Deformed Shape");
        assert_eq!(app.palette.selected, 0);
        // Down moves the highlight; Enter executes it and closes the palette.
        frame(
            &mut app,
            &ctx,
            vec![key(egui::Key::ArrowDown, egui::Modifiers::default())],
        );
        assert_eq!(app.palette.selected, 1);
        frame(
            &mut app,
            &ctx,
            vec![key(egui::Key::Enter, egui::Modifiers::default())],
        );
        assert!(!app.palette.is_open(), "executing closes the palette");
        assert_eq!(
            app.display.mode,
            ResultViewMode::Deformed,
            "the highlighted command actually ran"
        );
    }

    #[test]
    fn palette_tab_and_shift_tab_move_the_highlight() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        frame(&mut app, &ctx, vec![]);
        frame(&mut app, &ctx, vec![text("tog")]);
        frame(&mut app, &ctx, vec![]);
        frame(
            &mut app,
            &ctx,
            vec![key(egui::Key::Tab, egui::Modifiers::default())],
        );
        assert_eq!(app.palette.selected, 1);
        frame_mod(
            &mut app,
            &ctx,
            vec![key(egui::Key::Tab, egui::Modifiers::SHIFT)],
            egui::Modifiers::SHIFT,
        );
        assert_eq!(app.palette.selected, 0);
        assert!(app.palette.is_open(), "navigation never executes");
    }

    #[test]
    fn palette_escape_closes_without_running() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        frame(&mut app, &ctx, vec![]);
        let mode = app.display.mode;
        frame(
            &mut app,
            &ctx,
            vec![key(egui::Key::Escape, egui::Modifiers::default())],
        );
        assert!(!app.palette.is_open());
        assert_eq!(app.display.mode, mode, "nothing was executed");
    }

    #[test]
    fn palette_outside_click_closes() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        // Two warm-up frames: the first opens (and focuses), the second makes
        // the palette's widget rects available for hit-testing the click.
        frame(&mut app, &ctx, vec![]);
        frame(&mut app, &ctx, vec![]);
        // A click near the top-left corner is on the dimmed backdrop, well
        // outside the centred palette box.
        let pos = egui::pos2(10.0, 10.0);
        frame(
            &mut app,
            &ctx,
            vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    modifiers: egui::Modifiers::default(),
                },
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    modifiers: egui::Modifiers::default(),
                },
            ],
        );
        assert!(!app.palette.is_open());
    }

    #[test]
    fn palette_lists_disabled_commands_but_refuses_to_run_them() {
        let mut app = empty_app();
        let ctx = egui::Context::default();
        app.execute_command(Command::TogglePalette, &ctx);
        frame(&mut app, &ctx, vec![]);
        frame(&mut app, &ctx, vec![text("run analysis")]);
        frame(&mut app, &ctx, vec![]);
        // "Run Analysis" is listed (no model loaded) …
        assert_eq!(commands::search("run analysis")[0], Command::RunAnalysis);
        assert!(!app.command_is_enabled(Command::RunAnalysis));
        // … but Enter on it is refused: the palette stays open, nothing runs.
        frame(
            &mut app,
            &ctx,
            vec![key(egui::Key::Enter, egui::Modifiers::default())],
        );
        assert!(app.palette.is_open(), "disabled commands cannot execute");
        assert!(app.project.model.is_none());
        assert!(app.analysis_result().is_none());
    }

    #[test]
    fn palette_search_always_lists_disabled_commands() {
        // An empty query lists the whole registry, disabled entries included.
        let all = commands::search("");
        assert!(all.contains(&Command::Undo));
        assert!(all.contains(&Command::RunAnalysis));
        assert!(all.contains(&Command::ShowAll));
        assert_eq!(all.len(), Command::ALL.len());
    }
}
