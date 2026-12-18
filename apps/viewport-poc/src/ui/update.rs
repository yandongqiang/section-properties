//! Update prompt UI (release round D3): background check, non-modal
//! banner, About-dialog controls.  Prompt only — the banner opens
//! the GitHub release page in the browser; nothing is downloaded.
//!
//! The automatic check runs once at startup when
//! [`viewport_poc::update::should_auto_check`] allows (enabled +
//! daily throttle) and fails silently.  A manual check (About dialog
//! or command palette; the classic menu is frozen) always runs and
//! reports 已是最新 / 发现新版 / 检查失败 in the About dialog.

use std::sync::mpsc::{Receiver, channel};

use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::trf;
use viewport_poc::update::{self, ReleaseInfo, UpdatePrefs, Version};

use super::theme;

/// Outcome of one background fetch.
type CheckResult = Result<ReleaseInfo, String>;

/// What the About dialog reports about the last manual check.
#[derive(Debug, Clone, PartialEq)]
pub enum UpdateStatus {
    Idle,
    Checking,
    UpToDate,
    Newer(ReleaseInfo),
    Failed(String),
}

/// Update-check state carried by the app.
#[derive(Debug)]
pub struct UpdateUi {
    /// Persisted preferences (toggle / last check / skipped version).
    pub prefs: UpdatePrefs,
    /// In-flight background fetch, if any.
    rx: Option<Receiver<CheckResult>>,
    /// Whether the in-flight fetch was user-requested (feedback and
    /// the banner ignore the skipped-version filter for manual).
    manual: bool,
    /// Newer release to banner, until dismissed for this session.
    pub banner: Option<ReleaseInfo>,
    /// Last manual-check outcome for the About dialog.
    pub status: UpdateStatus,
    /// Automatic startup check already considered this session.
    auto_considered: bool,
}

impl UpdateUi {
    pub fn new(prefs: UpdatePrefs) -> Self {
        Self {
            prefs,
            rx: None,
            manual: false,
            banner: None,
            status: UpdateStatus::Idle,
            auto_considered: false,
        }
    }

    pub fn checking(&self) -> bool {
        self.rx.is_some()
    }
}

impl Default for UpdateUi {
    fn default() -> Self {
        Self::new(UpdatePrefs::default())
    }
}

impl ViewportApp {
    /// Start a background update check (no-op while one is running).
    /// Manual checks always run; automatic ones honour the toggle
    /// and the daily throttle.
    pub(crate) fn start_update_check(&mut self, manual: bool, ctx: &egui::Context) {
        if self.update.checking() {
            return;
        }
        if !manual && !update::should_auto_check(&self.update.prefs, update::now_unix()) {
            return;
        }
        self.update.manual = manual;
        if manual {
            self.update.status = UpdateStatus::Checking;
        }
        let (tx, rx) = channel();
        self.update.rx = Some(rx);
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = fetch_for_check();
            let _ = tx.send(result);
            ctx.request_repaint();
        });
    }

    /// Manual check from the About dialog / command palette.
    pub(crate) fn check_updates_now(&mut self, ctx: &egui::Context) {
        self.open_about();
        self.start_update_check(true, ctx);
    }

    /// Per-frame: consider the automatic startup check once, then
    /// collect a finished fetch.
    pub(crate) fn update_tick(&mut self, ctx: &egui::Context) {
        if !self.update.auto_considered {
            self.update.auto_considered = true;
            // Debug screenshot hook: NX_UPDATE_DEMO=<version> shows the
            // banner for a fabricated newer release, no network.
            #[cfg(debug_assertions)]
            if let Ok(demo) = std::env::var("NX_UPDATE_DEMO") {
                if let Some(version) = Version::parse(&demo) {
                    let info = ReleaseInfo {
                        tag: format!("v{}", version.to_string_plain()),
                        name: format!("雨燕 Apus v{}", version.to_string_plain()),
                        url: "https://github.com/yandongqiang/section-properties/releases"
                            .to_string(),
                        version,
                    };
                    self.update.status = UpdateStatus::Newer(info.clone());
                    self.update.banner = Some(info);
                    if std::env::var("NX_UPDATE_DEMO_ABOUT").is_ok() {
                        self.open_about();
                    }
                    return;
                }
            }
            self.start_update_check(false, ctx);
        }
        let Some(rx) = &self.update.rx else { return };
        let Ok(result) = rx.try_recv() else { return };
        self.update.rx = None;
        let manual = self.update.manual;
        // Any completed attempt restarts the daily throttle.
        self.update.prefs.last_check_unix = Some(update::now_unix());
        self.persist_settings();
        match result {
            Ok(info) => {
                let current = Version::current();
                if info.version > current {
                    if manual || update::should_prompt(&info, &current, &self.update.prefs) {
                        self.update.banner = Some(info.clone());
                    }
                    if manual {
                        self.update.status = UpdateStatus::Newer(info);
                    }
                } else if manual {
                    self.update.status = UpdateStatus::UpToDate;
                }
            }
            Err(e) => {
                // Automatic failures are silent (offline is normal).
                if manual {
                    self.update.status = UpdateStatus::Failed(e);
                }
            }
        }
    }

    /// Banner: 打开下载页 — open the release page, dismiss banner.
    fn update_open_download(&mut self, ctx: &egui::Context) {
        if let Some(info) = self.update.banner.take() {
            ctx.open_url(egui::OpenUrl::new_tab(info.url));
        }
    }

    /// Banner: 跳过此版本 — persist the skip, dismiss banner.
    fn update_skip_version(&mut self) {
        if let Some(info) = self.update.banner.take() {
            self.update.prefs.skipped_version = Some(info.version.to_string_plain());
            self.persist_settings();
        }
    }
}

/// The fetch itself (background thread).  Split out so the demo hook
/// above stays the only fabricated path.
fn fetch_for_check() -> CheckResult {
    update::fetch_latest()
}

/// Non-modal banner under the ribbon when a newer release exists.
pub fn show_banner(app: &mut ViewportApp, root: &mut egui::Ui) {
    let Some(info) = app.update.banner.clone() else {
        return;
    };
    egui::Panel::top("update_banner").show(root, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::header(trf!(
                "New version available: {}",
                "发现新版本 {}",
                info.tag
            )));
            if !info.name.is_empty() && info.name != info.tag {
                ui.label(theme::small(info.name.clone()));
            }
            ui.label(theme::small(trf!(
                "(current {})",
                "（当前 {}）",
                env!("CARGO_PKG_VERSION")
            )));
            if ui.button(tr("Open download page")).clicked() {
                app.update_open_download(ui.ctx());
            }
            if ui.button(tr("Remind me later")).clicked() {
                app.update.banner = None;
            }
            if ui.button(tr("Skip this version")).clicked() {
                app.update_skip_version();
            }
        });
    });
}

/// About-dialog update section: toggle, manual check, last result.
pub fn show_about_section(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.separator();
    ui.label(theme::header(tr("Updates")));
    let mut enabled = app.update.prefs.enabled;
    if ui
        .checkbox(
            &mut enabled,
            tr("Check for updates automatically (once a day)"),
        )
        .changed()
    {
        app.update.prefs.enabled = enabled;
        app.persist_settings();
    }
    ui.label(theme::small(tr(
        "Only asks GitHub for the latest release number; nothing is downloaded or installed automatically.",
    )));
    ui.horizontal_wrapped(|ui| {
        let checking = app.update.checking();
        if ui
            .add_enabled(!checking, egui::Button::new(tr("Check for updates")))
            .clicked()
        {
            let ctx = ui.ctx().clone();
            app.start_update_check(true, &ctx);
        }
        match &app.update.status {
            UpdateStatus::Idle => {}
            UpdateStatus::Checking => {
                ui.spinner();
                ui.label(tr("Checking…"));
            }
            UpdateStatus::UpToDate => {
                ui.label(trf!(
                    "Already up to date ({})",
                    "已是最新版本（{}）",
                    env!("CARGO_PKG_VERSION")
                ));
            }
            UpdateStatus::Newer(info) => {
                ui.label(trf!("New version available: {}", "发现新版本 {}", info.tag));
                if ui.button(tr("Open download page")).clicked() {
                    ui.ctx().open_url(egui::OpenUrl::new_tab(info.url.clone()));
                }
            }
            UpdateStatus::Failed(e) => {
                ui.label(trf!("Update check failed: {e}", "检查更新失败：{e}"));
            }
        }
    });
    if let Some(skipped) = app.update.prefs.skipped_version.clone() {
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::small(trf!(
                "Skipping version {}",
                "已跳过版本 {}",
                skipped
            )));
            if ui.button(tr("Clear skip")).clicked() {
                app.update.prefs.skipped_version = None;
                app.persist_settings();
            }
        });
    }
}

#[cfg(test)]
mod tests {
    /// Every literal passed to `tr` here has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("update.rs");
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
