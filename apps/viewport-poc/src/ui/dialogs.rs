//! Modal dialogs (currently: the unsaved-changes confirmation).

use egui;

use viewport_poc::app_state::AppMessage;

use crate::ViewportApp;
use viewport_poc::i18n::tr;

/// Draw the unsaved-changes dialog when it is pending.
pub fn show_unsaved_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.show_unsaved_dialog {
        return;
    }
    egui::Window::new(tr("Unsaved Changes"))
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(tr("You have unsaved changes."));
            ui.label(tr("Save before proceeding?"));
            ui.horizontal(|ui| {
                if ui.button(tr("Save")).clicked() {
                    let has_path = app.project_path.is_some();
                    if has_path {
                        if app.do_save() {
                            app.execute_pending();
                        }
                    } else {
                        let p = std::path::PathBuf::from(app.file_path_input.trim());
                        if p.as_os_str().is_empty() {
                            app.messages.push(AppMessage::error(tr(
                                "No file path. Enter a path or cancel.",
                            )));
                        } else if app.save_to_path(&p) {
                            app.execute_pending();
                        }
                    }
                }
                if ui.button(tr("Don't Save")).clicked() {
                    app.execute_pending();
                }
                if ui.button(tr("Cancel")).clicked() {
                    app.show_unsaved_dialog = false;
                    app.pending_action = crate::PendingAction::None;
                }
            });
        });
}

/// Close requested while a background job runs: cancel it and exit, or keep
/// running (GUI optimisation round — editing is locked during a run).
pub fn show_exit_while_running_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.exit_job_dialog {
        return;
    }
    if !app.job_running() {
        // The job finished meanwhile: nothing left to confirm.
        app.exit_job_dialog = false;
        return;
    }
    egui::Window::new(tr("Computation running"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show(ctx, |ui| {
            ui.label(tr("A background computation is still running."));
            ui.label(tr("Cancel it and exit, or keep it running?"));
            ui.horizontal(|ui| {
                if ui.button(tr("Cancel computation and exit")).clicked() {
                    app.cancel_job();
                    app.exit_job_dialog = false;
                    app.exit_confirmed = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                if ui.button(tr("Keep running")).clicked() {
                    app.exit_job_dialog = false;
                }
            });
        });
}
