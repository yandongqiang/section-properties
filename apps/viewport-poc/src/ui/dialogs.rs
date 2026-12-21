//! Modal dialogs (currently: the unsaved-changes confirmation).

use egui;

use viewport_poc::app_state::AppMessage;

use crate::ViewportApp;
use viewport_poc::i18n::{tr, trf};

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

/// L1 crash-recovery prompt: an autosave newer than the project file
/// was found at startup.  Recover loads the autosave (the project
/// file itself is untouched until the user saves); Discard deletes
/// the autosave; Later keeps both and asks again next launch.
pub fn show_recovery_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some((proj, auto)) = app.recovery_offer.clone() else {
        return;
    };
    let mut done = false;
    egui::Window::new(tr("Recover autosaved project?"))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show(ctx, |ui| {
            ui.label(trf!(
                "An autosave newer than {} was found:",
                "发现比 {} 更新的自动保存文件：",
                proj.display()
            ));
            ui.label(auto.display().to_string());
            ui.label(tr(
                "Recover loads the autosave; the project file is not overwritten until you save.",
            ));
            ui.horizontal(|ui| {
                if ui.button(tr("Recover")).clicked() {
                    // Load autosave content, but keep saving to the
                    // real project path (dirty until saved).
                    app.open_from_path(&auto);
                    app.project_path = Some(proj.clone());
                    app.file_path_input = proj.to_string_lossy().to_string();
                    app.saved_fingerprint = None;
                    done = true;
                }
                if ui.button(tr("Discard autosave")).clicked() {
                    let _ = std::fs::remove_file(&auto);
                    done = true;
                }
                if ui.button(tr("Later")).clicked() {
                    done = true;
                }
            });
        });
    if done {
        app.recovery_offer = None;
    }
}
