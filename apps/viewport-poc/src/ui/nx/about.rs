//! About dialog (quick-wins round): version, embedded git hash and
//! build date (see `build.rs`), Civil NX registry counts computed
//! from the registry data, and the log-file path — everything a bug
//! report needs, with a copy button.
//!
//! Wired through the ribbon (Apps › This App) and the command palette
//! only — the classic menu is frozen (yan, 2026-12-14), so no Help ›
//! About entry is added there.

use crate::ViewportApp;
use crate::ui::dock::DockableWindow;
use egui;
use viewport_poc::i18n::tr;
use viewport_poc::trf;

use super::super::theme;

/// Normalise the embedded git hash: trimmed, plausible hex (with an
/// optional `-dirty` suffix), anything else — empty, missing, garbage
/// from a tarball build — becomes `"unknown"`.
pub fn normalize_hash(raw: &str) -> &str {
    let h = raw.trim();
    let core = h.strip_suffix("-dirty").unwrap_or(h);
    if core.len() >= 7 && core.chars().all(|c| c.is_ascii_hexdigit()) {
        h
    } else {
        "unknown"
    }
}

/// Short git hash embedded by `build.rs` (`"unknown"` without `.git`).
pub fn git_hash() -> &'static str {
    normalize_hash(env!("NX_GIT_HASH"))
}

/// Build date embedded by `build.rs` (UTC `YYYY-MM-DD`).
pub fn build_date() -> &'static str {
    let d = env!("NX_BUILD_DATE").trim();
    if d.len() == 10 { d } else { "unknown" }
}

/// Plain-text version block for bug reports (language-independent).
pub fn version_block() -> String {
    let (done, partial, todo) = super::registry::status_counts();
    format!(
        "雨燕 Apus {}\ngit {}\nbuild {}\nregistry: {} implemented / {} partial / {} placeholder ({} total)\nlog {}",
        env!("CARGO_PKG_VERSION"),
        git_hash(),
        build_date(),
        done,
        partial,
        todo,
        done + partial + todo,
        crate::ui::diagnostics::log_file_path().display()
    )
}

impl ViewportApp {
    /// Open the About dialog (ribbon / command palette).
    pub(crate) fn open_about(&mut self) {
        self.about_open = true;
    }
}

pub fn show_windows(app: &mut ViewportApp, ctx: &egui::Context) {
    if !app.about_open {
        return;
    }
    let mut open = true;
    let mut close = false;
    let (done, partial, todo) = super::registry::status_counts();
    let id = egui::Id::unique("nx_about");
    egui::Window::new(tr("About"))
        .id(id)
        .collapsible(true)
        .resizable(false)
        .default_pos(egui::pos2(760.0, 220.0))
        .default_width(440.0)
        .dockable(ctx, id, tr("About"))
        .open(&mut open)
        .show_scrolled_ro(ctx, |ui| {
            ui.set_max_width(520.0);
            // Brand lockup; text title only if the artwork is
            // unavailable.  The lockup already carries the English
            // tagline, so the translated subtitle stays for ZH.
            if !super::super::brand::logo(ui, 64.0) {
                ui.label(theme::header("雨燕 Apus"));
            }
            ui.label(theme::small(tr(
                "Structural analysis and design for bridges and buildings.",
            )));
            ui.separator();
            egui::Grid::new("nx_about_grid")
                .num_columns(2)
                .spacing([16.0, 4.0])
                .show(ui, |ui| {
                    ui.label(tr("Version"));
                    ui.label(theme::mono(env!("CARGO_PKG_VERSION")));
                    ui.end_row();
                    ui.label(tr("Git commit"));
                    ui.label(theme::mono(git_hash()));
                    ui.end_row();
                    ui.label(tr("Build date (UTC)"));
                    ui.label(theme::mono(build_date()));
                    ui.end_row();
                    ui.label(tr("Civil NX commands"));
                    ui.label(trf!(
                        "{} implemented · {} partial · {} placeholder ({} total)",
                        "已实现 {} · 部分 {} · 占位 {}（共 {}）",
                        done,
                        partial,
                        todo,
                        done + partial + todo
                    ));
                    ui.end_row();
                    ui.label(tr("Log file"));
                    ui.label(theme::small(
                        crate::ui::diagnostics::log_file_path()
                            .display()
                            .to_string(),
                    ));
                    ui.end_row();
                });
            ui.label(theme::small(tr(
                "Attach the version block and the log file when reporting a problem. On Windows, NX_CONSOLE=1 restores a console window for live output.",
            )));
            super::super::update::show_about_section(app, ui);
            ui.separator();
            super::super::ai::show_settings_section(app, ui);
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button(tr("Copy version info")).clicked() {
                    ctx.copy_text(version_block());
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if !open || close {
        app.about_open = false;
    }
}

/// Debug screenshot hook: `NX_ABOUT_DEMO=1` opens the About dialog.
#[cfg(debug_assertions)]
pub fn apply_demo(app: &mut ViewportApp) {
    if std::env::var("NX_ABOUT_DEMO").is_ok() {
        app.open_about();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hash_fallback_logic() {
        assert_eq!(normalize_hash("9992ab6c1234"), "9992ab6c1234");
        assert_eq!(normalize_hash(" 9992ab6c1234-dirty "), "9992ab6c1234-dirty");
        assert_eq!(normalize_hash(""), "unknown");
        assert_eq!(normalize_hash("unknown"), "unknown");
        assert_eq!(normalize_hash("not-a-hash"), "unknown");
        assert_eq!(normalize_hash("abc"), "unknown");
        // Whatever this build embedded, it is normalised.
        assert_eq!(git_hash(), normalize_hash(git_hash()));
        assert!(build_date() == "unknown" || build_date().len() == 10);
    }

    #[test]
    fn version_block_carries_counts() {
        let (done, partial, todo) = super::super::registry::status_counts();
        let block = version_block();
        assert!(block.starts_with("雨燕 Apus "), "{block}");
        assert!(block.contains(env!("CARGO_PKG_VERSION")));
        assert!(block.contains(&format!("{} total", done + partial + todo)));
    }

    /// Every literal passed to `tr` here has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("about.rs");
        let mut missing = Vec::new();
        for (i, _) in src.match_indices("tr(\"") {
            let rest = &src[i + 4..];
            let Some(end) = rest.find('"') else { continue };
            let lit = &rest[..end];
            if lit.chars().any(|c| c.is_ascii_alphabetic()) && viewport_poc::i18n::zh(lit).is_none()
            {
                missing.push(lit.to_string());
            }
        }
        assert!(missing.is_empty(), "missing zh: {missing:?}");
    }
}
