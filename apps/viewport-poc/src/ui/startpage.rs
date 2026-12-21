//! Start page （开始页， GUI round G1) — the launch overlay.
//!
//! Shown on launch when the persisted setting is on (default) and no
//! project file was given on the command line; dismissed into the empty
//! (or current) model with 关闭 / Esc, and reopenable any time from the
//! Ribbon 首页 button.  It is a navigation surface only: every entry
//! dispatches an existing [`Command`] (dirty-guarded like the File menu)
//! or the shared recent-file open path — no second model lifecycle.
//!
//! Contents: 新建 / 打开， 示例模型 (presets), 向导 (bridge + general
//! wizards), AI 助手， 用户手册 link, 最近文件 (persisted, missing files
//! marked and removable, never auto-deleted), 收藏命令 quick launch, and
//! the start-page settings themselves （启动时显示 toggle + 最近文件上限，
//! both GUI-editable with code defaults, persisted immediately).

use egui;

use super::commands::Command;
use super::icons::{self, IconFn};
use super::theme;
use crate::ViewportApp;
use viewport_poc::i18n::{tr, trs};
use viewport_poc::model::PresetModel;
use viewport_poc::trf;

/// User manual (repository `docs/README.md`, the manual index).
pub const MANUAL_URL: &str =
    "https://github.com/yandongqiang/section-properties/blob/main/docs/README.md";

/// Whether the start page shows on launch: the persisted toggle, skipped
/// when a CLI project argument was given; `forced` (`NX_START=1/0`, for
/// screenshots / automation) overrides both.
pub fn should_show_on_launch(
    show_setting: bool,
    cli_project_given: bool,
    forced: Option<bool>,
) -> bool {
    match forced {
        Some(v) => v,
        None => show_setting && !cli_project_given,
    }
}

/// `NX_START=1/0` override, when set.
fn forced_from_env() -> Option<bool> {
    match std::env::var("NX_START").as_deref() {
        Ok("1") => Some(true),
        Ok("0") => Some(false),
        _ => None,
    }
}

/// Decide + set the launch state (called once from `main`, after the CLI
/// project — if any — has been opened).
pub fn maybe_show_on_launch(app: &mut ViewportApp, cli_project_given: bool) {
    let forced = forced_from_env().or_else(|| {
        // Debug screenshot / sweep hooks drive the UI directly; the start
        // page must not cover them (NX_START=1 still forces it on).
        #[cfg(debug_assertions)]
        {
            const DEMO_ENV: [&str; 13] = [
                "NX_SWEEP",
                "NX_PRESET",
                "NX_TAB",
                "NX_OPEN",
                "NX_BIG",
                "NX_AI_DEMO",
                "NX_MODE",
                "NX_VIEW",
                "NX_RESULTS_DEMO",
                "NX_ANALYSIS_DEMO",
                "NX_CAPTURE_DEMO",
                "NX_REPORT_DEMO",
                "NX_P4_DEMO",
            ];
            if DEMO_ENV.iter().any(|k| std::env::var_os(k).is_some()) {
                return Some(false);
            }
        }
        None
    });
    app.start_open = should_show_on_launch(app.nav.show_start_page, cli_project_given, forced);
}

/// Open the start page (Ribbon 首页 button).
pub fn open(app: &mut ViewportApp) {
    app.start_open = true;
    app.start_notice = None;
}

/// One start-page action, collected while drawing and applied after
/// (the draw code borrows the app throughout).
enum Action {
    Command(Command),
    OpenRecent(String),
    RemoveRecent(String),
    ClearMissing,
    OpenManual,
    Close,
}

/// Draw the start page for one frame.  No-op when closed.
pub fn show(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.start_open {
        return;
    }
    if !super::theme::ime_active(ctx) && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        app.start_open = false;
        return;
    }
    let screen = ctx.content_rect();
    let width = (screen.width() * 0.72)
        .clamp(680.0, 980.0)
        .min(screen.width() - 24.0);
    let height = (screen.height() * 0.82)
        .clamp(480.0, 680.0)
        .min(screen.height() - 24.0);
    let rect = egui::Rect::from_center_size(screen.center(), egui::vec2(width, height));

    let mut action: Option<Action> = None;
    let mut settings_changed = false;
    egui::Area::new(egui::Id::unique("start_page"))
        .order(egui::Order::Foreground)
        .fixed_pos(screen.min)
        .show(ctx, |ui| {
            let _backdrop = ui.allocate_response(screen.size(), egui::Sense::click());
            ui.painter()
                .rect_filled(screen, 0.0, theme::scrim(app.dark_mode));
            ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
                egui::Frame::window(ui.style()).show(ui, |ui| {
                    ui.set_width(width - 16.0);
                    ui.set_height(height - 16.0);
                    header(app, ui);
                    ui.separator();
                    // Two columns: actions | recent + favourites.
                    let col_h = height - 174.0;
                    ui.horizontal_top(|ui| {
                        ui.vertical(|ui| {
                            ui.set_width(300.0);
                            ui.set_height(col_h);
                            actions_column(app, ui, &mut action);
                        });
                        ui.separator();
                        ui.vertical(|ui| {
                            ui.set_width(width - 348.0);
                            ui.set_height(col_h);
                            recent_column(app, ui, &mut action);
                        });
                    });
                    ui.separator();
                    footer(app, ui, &mut action, &mut settings_changed);
                });
            });
        });

    if settings_changed {
        app.persist_settings();
    }
    match action {
        Some(Action::Command(cmd)) => {
            app.start_open = false;
            app.execute_command(cmd, ctx);
        }
        Some(Action::OpenRecent(path)) => {
            let p = std::path::PathBuf::from(&path);
            if p.is_file() {
                app.start_open = false;
                app.request_open_path(p);
            } else {
                // Missing file: say so in place, keep the entry (the user
                // may reconnect the drive), offer removal beside it.
                app.start_notice = Some(trf!("File not found: {path}", "文件不存在：{path}"));
            }
        }
        Some(Action::RemoveRecent(path)) => {
            if app.nav.remove_recent_file(&path) {
                app.persist_settings();
            }
        }
        Some(Action::ClearMissing) => {
            let before = app.nav.recent_files.len();
            app.nav
                .recent_files
                .retain(|p| std::path::Path::new(p).is_file());
            if app.nav.recent_files.len() != before {
                app.persist_settings();
            }
            app.start_notice = None;
        }
        Some(Action::OpenManual) => {
            ctx.open_url(egui::OpenUrl::new_tab(MANUAL_URL));
        }
        Some(Action::Close) => app.start_open = false,
        None => {}
    }
}

fn header(app: &ViewportApp, ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        // Brand lockup; text title only if the artwork is unavailable.
        if !super::brand::logo(ui, 40.0) {
            ui.label(
                egui::RichText::new(trf!("雨燕 Apus — Start", "雨燕 Apus — 开始页"))
                    .size(18.0)
                    .strong(),
            );
        }
        ui.label(
            theme::small(trf!("Version {}", "版本 {}", env!("CARGO_PKG_VERSION")))
                .color(ui.visuals().weak_text_color()),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                theme::small(trf!(
                    "Ctrl+Shift+P: command palette (pinyin initials work)",
                    "Ctrl+Shift+P：命令面板（支持拼音首字母）"
                ))
                .color(ui.visuals().weak_text_color()),
            );
        });
    });
    let _ = app;
}

/// A full-width action row: fixed-size icon + label (consistent sizes).
fn action_row(ui: &mut egui::Ui, icon: IconFn, label: &str, hint: &str) -> bool {
    let resp = icons::icon_text_button(ui, icon, label, false, true);
    let resp = if hint.is_empty() {
        resp
    } else {
        resp.on_hover_text(hint)
    };
    resp.clicked()
}

fn section(ui: &mut egui::Ui, title: String) {
    ui.add_space(6.0);
    ui.label(theme::header(title));
    ui.add_space(2.0);
}

fn actions_column(app: &ViewportApp, ui: &mut egui::Ui, action: &mut Option<Action>) {
    section(ui, trf!("New / Open", "新建 / 打开"));
    if action_row(ui, icons::new_file, &Command::New.label(), "") {
        *action = Some(Action::Command(Command::New));
    }
    if action_row(ui, icons::open_folder, &Command::Open.label(), "") {
        *action = Some(Action::Command(Command::Open));
    }

    section(ui, trf!("Sample models", "示例模型"));
    // Two columns so every sample is visible without scrolling.
    egui::Grid::new("start_presets")
        .num_columns(2)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            for (i, &preset) in PresetModel::all().iter().enumerate() {
                let cmd = Command::LoadPreset(preset);
                if ui
                    .add(egui::Button::new(theme::body(trs(preset.name()))).frame(false))
                    .clicked()
                {
                    *action = Some(Action::Command(cmd));
                }
                if i % 2 == 1 {
                    ui.end_row();
                }
            }
        });

    section(ui, trf!("Wizards", "向导"));
    for cmd in [
        Command::Bridge(super::nx::bridge::BridgeTool::PscBox),
        Command::Bridge(super::nx::bridge::BridgeTool::SteelComposite),
        Command::General(super::nx::general::GenTool::Frame),
        Command::General(super::nx::general::GenTool::Truss),
    ] {
        if action_row(ui, icons::cube, &cmd.label(), "") {
            *action = Some(Action::Command(cmd));
        }
    }

    section(ui, trf!("Help & AI", "帮助与 AI"));
    if action_row(ui, icons::agent, &Command::AiAssistant.label(), "") {
        *action = Some(Action::Command(Command::AiAssistant));
    }
    if action_row(
        ui,
        icons::outline,
        &trf!("User manual (online)", "用户手册（在线）"),
        MANUAL_URL,
    ) {
        *action = Some(Action::OpenManual);
    }
    let _ = app;
}

fn recent_column(app: &ViewportApp, ui: &mut egui::Ui, action: &mut Option<Action>) {
    ui.horizontal(|ui| {
        ui.label(theme::header(trf!("Recent files", "最近文件")));
        let missing = app
            .nav
            .recent_files
            .iter()
            .filter(|p| !std::path::Path::new(p).is_file())
            .count();
        if missing > 0
            && ui
                .small_button(trf!("Remove missing ({})", "移除失效项（{}）", missing))
                .clicked()
        {
            *action = Some(Action::ClearMissing);
        }
    });
    if let Some(notice) = &app.start_notice {
        ui.label(theme::small(notice.clone()).color(theme::ERROR_C));
    }
    if app.nav.recent_files.is_empty() {
        ui.label(
            theme::body(trf!(
                "No recent files yet — open or save a project and it will appear here.",
                "暂无最近文件——打开或保存项目后会出现在这里。"
            ))
            .color(ui.visuals().weak_text_color()),
        );
    }
    egui::ScrollArea::vertical()
        .id_salt("start_recent")
        .max_height(240.0)
        .show(ui, |ui| {
            for path in &app.nav.recent_files {
                let p = std::path::Path::new(path);
                let exists = p.is_file();
                let name = p
                    .file_name()
                    .map(|n| n.to_string_lossy().to_string())
                    .unwrap_or_else(|| path.clone());
                ui.horizontal(|ui| {
                    let mut text = egui::RichText::new(&name).size(theme::TEXT_BODY);
                    if !exists {
                        text = text.color(ui.visuals().weak_text_color()).strikethrough();
                    }
                    if ui
                        .add(egui::Button::new(text).frame(false))
                        .on_hover_text(path.as_str())
                        .clicked()
                    {
                        *action = Some(Action::OpenRecent(path.clone()));
                    }
                    if !exists {
                        ui.label(theme::small(trf!("missing", "不存在")).color(theme::ERROR_C));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .small_button(trf!("Remove", "移除"))
                            .on_hover_text(trf!(
                                "Remove from the recent list (the file itself is untouched)",
                                "从最近列表移除（不删除文件本身）"
                            ))
                            .clicked()
                        {
                            *action = Some(Action::RemoveRecent(path.clone()));
                        }
                    });
                });
                ui.label(theme::small(path.clone()).color(ui.visuals().weak_text_color()));
            }
        });

    section(ui, trf!("Favourite commands", "收藏命令"));
    let favorites: Vec<Command> = app
        .nav
        .favorite_commands
        .iter()
        .filter_map(|id| Command::by_id(id))
        .collect();
    if favorites.is_empty() {
        ui.label(
            theme::body(trf!(
                "None yet — star commands in the command palette (Ctrl+Shift+P).",
                "暂无——在命令面板（Ctrl+Shift+P）中收藏命令。"
            ))
            .color(ui.visuals().weak_text_color()),
        );
    }
    for cmd in favorites {
        if ui
            .add(egui::Button::new(theme::body(cmd.label())).frame(false))
            .clicked()
        {
            *action = Some(Action::Command(cmd));
        }
    }
}

fn footer(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    action: &mut Option<Action>,
    settings_changed: &mut bool,
) {
    ui.horizontal(|ui| {
        if ui
            .checkbox(
                &mut app.nav.show_start_page,
                trf!("Show start page on launch", "启动时显示开始页"),
            )
            .changed()
        {
            *settings_changed = true;
        }
        ui.separator();
        ui.label(theme::body(trf!("Recent-file limit", "最近文件上限")));
        let mut limit = app.nav.recent_limit as i64;
        if ui
            .add(egui::DragValue::new(&mut limit).range(1..=50))
            .changed()
        {
            app.nav.recent_limit = limit.clamp(1, 50) as usize;
            app.nav.recent_files.truncate(app.nav.recent_limit);
            *settings_changed = true;
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui
                .button(trf!("Close (empty model)", "关闭（进入空模型）"))
                .clicked()
            {
                *action = Some(Action::Close);
            }
        });
    });
    let _ = tr;
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-startpage-test-settings.json"),
            None,
        )
    }

    #[test]
    fn launch_logic_setting_cli_and_override() {
        // Default on, no CLI project → show.
        assert!(should_show_on_launch(true, false, None));
        // CLI project argument skips the start page.
        assert!(!should_show_on_launch(true, true, None));
        // Setting off → never (without the env override).
        assert!(!should_show_on_launch(false, false, None));
        // NX_START override wins both ways.
        assert!(should_show_on_launch(false, true, Some(true)));
        assert!(!should_show_on_launch(true, false, Some(false)));
    }

    #[test]
    fn start_page_draws_headlessly_and_esc_dismisses() {
        let mut app = app();
        app.nav.recent_files = vec![
            "/definitely/missing/model.saproject".to_string(),
            std::env::temp_dir()
                .join("sp-startpage-recent.saproject")
                .to_string_lossy()
                .to_string(),
        ];
        std::fs::write(
            std::env::temp_dir().join("sp-startpage-recent.saproject"),
            b"{}",
        )
        .unwrap();
        app.nav.toggle_favorite("analysis.run");
        open(&mut app);
        assert!(app.start_open);
        let ctx = egui::Context::default();
        crate::ui::fonts::install(&ctx);
        let frame = |app: &mut ViewportApp, events: Vec<egui::Event>| {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1400.0, 900.0),
                )),
                events,
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                let ctx = &root.ctx().clone();
                show(app, ctx);
            }));
        };
        frame(&mut app, vec![]);
        frame(&mut app, vec![]);
        assert!(app.start_open, "drawing alone does not dismiss");
        frame(
            &mut app,
            vec![egui::Event::Key {
                key: egui::Key::Escape,
                physical_key: Some(egui::Key::Escape),
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::default(),
            }],
        );
        assert!(!app.start_open, "Esc dismisses to the empty model");
        assert!(app.project.model.is_none());
    }

    /// Every literal passed to `tr` here has a Chinese entry (the rest of
    /// the strings are `trf!` with inline Chinese).
    #[test]
    fn zh_coverage() {
        let src = include_str!("startpage.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let Some(end) = rest.find('"') else { continue };
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
