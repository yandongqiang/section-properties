//! Command Line — MIDAS Gen NX operation surface.
//!
//! Gen NX keeps a persistent input line (below the model window) where the
//! user types a **command key / name** and presses **Enter** to invoke it;
//! **Esc** clears the line, and the recognised command is previewed live.  This
//! module renders that line as a thin bottom panel directly above the status
//! bar.
//!
//! # One matcher, one execution path
//!
//! Matching reuses [`commands::search`] — the same ranked matcher as the
//! command palette (Ctrl+Shift+P) — so there is a single search
//! implementation, and running reuses
//! [`ViewportApp::execute_command`], so there is a single execution path.
//!
//! The line's buffer + last result live in egui's **data map** (the
//! established workaround for the frozen [`ViewportApp`](crate::ViewportApp)
//! field list), so nothing is added to the app struct.

use egui;

use viewport_poc::i18n::{Lang, t};

use super::commands;
use super::theme::{self, TextPalette};
use crate::ViewportApp;

/// Data-map key holding the command-line state.
const CL_ID: &str = "command_line";

/// The command line's persistent state.
#[derive(Clone, Default)]
struct CommandLineState {
    /// The text typed so far.
    input: String,
    /// The outcome of the last submitted command (shown until the next one).
    status: Option<String>,
}

/// Draw the Command Line for one frame.
///
/// Always visible (a Gen NX command line is a persistent surface, not a modal
/// one).  Must be called from `main.rs` **before** the centre panel so it
/// claims its bottom strip.
pub fn show_command_line(app: &mut ViewportApp, ctx: &egui::Context) {
    let id = egui::Id::new(CL_ID);
    let mut state = ctx
        .data(|d| d.get_temp::<CommandLineState>(id))
        .unwrap_or_default();
    let lang = app.lang;
    let text = TextPalette::for_theme(app.dark_mode);

    let mut submitted: Option<String> = None;
    egui::TopBottomPanel::bottom("command_line").show(ctx, |ui| {
        ui.horizontal(|ui| {
            ui.label(theme::small(t(lang, "cmdline.label")));
            // Reserve room on the right for the live preview / last result.
            let width = (ui.available_width() - 240.0).clamp(120.0, 720.0);
            let resp = ui.add_sized(
                [width, 22.0],
                egui::TextEdit::singleline(&mut state.input).hint_text(t(lang, "cmdline.hint")),
            );
            // Enter submits (TextEdit consumes the key and drops focus).
            if resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                submitted = Some(state.input.trim().to_string());
            }
            // Esc clears the line in place (focus kept).
            if resp.has_focus() && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                state.input.clear();
                state.status = None;
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if let Some(status) = state.status.as_deref() {
                    ui.label(theme::small(status).color(text.help));
                } else if !state.input.trim().is_empty() {
                    match commands::search(state.input.trim()).first() {
                        Some(&cmd) => {
                            let enabled = app.command_is_enabled(cmd);
                            let mut preview = format!("\u{2192} {}", cmd.label());
                            if !enabled {
                                preview.push_str(" (unavailable)");
                            }
                            ui.label(theme::small(preview).color(if enabled {
                                text.help
                            } else {
                                text.stale
                            }));
                        }
                        None => {
                            ui.label(theme::small(t(lang, "cmdline.unknown")).color(text.stale));
                        }
                    }
                }
            });
        });
    });

    if let Some(input) = submitted {
        if !input.is_empty() {
            state.status = Some(run_input(app, ctx, &input, lang));
        }
    }

    ctx.data_mut(|d| d.insert_temp(id, state));
}

/// Resolve and run one command-line submission, returning the status message.
fn run_input(app: &mut ViewportApp, ctx: &egui::Context, input: &str, lang: Lang) -> String {
    let Some(&cmd) = commands::search(input).first() else {
        return format!("{}: {input}", t(lang, "cmdline.unknown"));
    };
    if !app.command_is_enabled(cmd) {
        let reason = app.command_disabled_reason(cmd).unwrap_or("unavailable");
        return format!("{} \u{2014} {reason}", cmd.label());
    }
    app.execute_command(cmd, ctx);
    format!("{} {}", t(lang, "cmdline.executed"), cmd.label())
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::persistence;

    fn beam_app() -> ViewportApp {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        let mut m = EditModel::new();
        m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_node(4.0, 0.0, 0.0).unwrap();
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
            show_command_line(app, ctx);
        });
    }

    /// The line draws headlessly with no prior state.
    #[test]
    fn command_line_draws_headlessly() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        frame(&mut app, &ctx);
        frame(&mut app, &ctx);
    }

    /// A known command resolves, runs through the single execution path, and
    /// reports success.
    #[test]
    fn known_command_runs_and_reports() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        let lang = app.lang;
        let msg = run_input(&mut app, &ctx, "toggle deformed", lang);
        assert!(
            msg.contains("Toggle Deformed Shape"),
            "status should name the command: {msg}"
        );
        assert_eq!(
            app.display.mode,
            viewport_poc::display::ResultViewMode::Deformed
        );
    }

    /// An unknown query reports rather than silently doing nothing.
    #[test]
    fn unknown_command_reports() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        let lang = app.lang;
        let msg = run_input(&mut app, &ctx, "zzz not a command", lang);
        assert!(msg.contains("zzz not a command"), "got {msg}");
        assert_eq!(
            msg,
            format!("{}: zzz not a command", t(lang, "cmdline.unknown"))
        );
    }

    /// A disabled command is refused with its reason (nothing runs).
    #[test]
    fn disabled_command_is_refused() {
        let mut app = ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        );
        let ctx = egui::Context::default();
        // No model → Run Analysis is disabled.
        let lang = app.lang;
        let msg = run_input(&mut app, &ctx, "run analysis", lang);
        assert!(!msg.is_empty());
        assert!(app.analysis_result().is_none(), "nothing ran");
    }

    /// The buffer persists across frames (state lives in the data map).
    #[test]
    fn buffer_persists_across_frames() {
        let mut app = beam_app();
        let ctx = egui::Context::default();
        ctx.data_mut(|d| {
            d.insert_temp(
                egui::Id::new(CL_ID),
                CommandLineState {
                    input: "fit".to_string(),
                    status: None,
                },
            );
        });
        frame(&mut app, &ctx);
        let state = ctx
            .data(|d| d.get_temp::<CommandLineState>(egui::Id::new(CL_ID)))
            .unwrap();
        assert_eq!(state.input, "fit");
    }
}
