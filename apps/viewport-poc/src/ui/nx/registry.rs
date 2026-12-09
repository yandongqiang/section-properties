//! The single Civil NX command registry.
//!
//! Every tab → panel → command of the replicated MIDAS Civil NX ribbon is
//! declared here **once**, with its implementation status.  The ribbon, the
//! Tree Menu's *Menu* tab, the placeholder dialog and the generated feature
//! map all read this table, so the status of any command is greppable:
//!
//! ```text
//! rg 'todo\("' apps/viewport-poc/src/ui/nx/registry.rs      # placeholders
//! rg 'part\("' apps/viewport-poc/src/ui/nx/registry.rs      # partial
//! rg 'done\("' apps/viewport-poc/src/ui/nx/registry.rs      # implemented
//! ```
//!
//! Wiring a placeholder later is a one-line change: replace `todo(label,
//! phase)` with `done(label, Command::…)` (adding the `Command` first).

use viewport_poc::app_state::SolverBackend;
use viewport_poc::camera::StandardView;
use viewport_poc::display::ResultViewMode;

use super::super::commands::Command;
use super::super::module::WorkModule;

/// Implementation status of one Civil NX command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Wired to an existing command with equivalent behaviour.
    Done,
    /// Wired, but narrower than Civil NX (see the item's note).
    Partial,
    /// Placeholder — nothing behind it yet.
    Todo,
}

impl Status {
    /// Marker used in the generated feature map.
    #[cfg_attr(not(test), allow(dead_code))]
    pub const fn label(self) -> &'static str {
        match self {
            Status::Done => "已实现",
            Status::Partial => "部分",
            Status::Todo => "占位",
        }
    }

    /// ASCII marker used in the UI (the bundled egui fonts carry no CJK
    /// glyphs, so on-screen text stays English).
    pub const fn ui_label(self) -> &'static str {
        match self {
            Status::Done => "Implemented",
            Status::Partial => "Partially implemented",
            Status::Todo => "Not implemented",
        }
    }
}

/// One ribbon command.
#[derive(Debug, Clone, Copy)]
pub struct NxItem {
    /// Civil NX command name (English, as in Civil NX).
    pub label: &'static str,
    /// Command run on click (`None` for placeholders).
    pub command: Option<Command>,
    pub status: Status,
    /// Roadmap phase that will implement / complete it (0 = already done).
    pub phase: u8,
    /// Short note: what is missing (Partial / Todo) or how it maps (Done).
    pub note: &'static str,
    /// Civil NX drop-down entries under this command (placeholders unless
    /// listed as separate items).
    pub sub: &'static [&'static str],
}

/// Implemented command.
pub const fn done(label: &'static str, command: Command) -> NxItem {
    NxItem {
        label,
        command: Some(command),
        status: Status::Done,
        phase: 0,
        note: "",
        sub: &[],
    }
}

/// Partially implemented command: runs `command`, `note` says what is missing.
pub const fn part(label: &'static str, command: Command, phase: u8, note: &'static str) -> NxItem {
    NxItem {
        label,
        command: Some(command),
        status: Status::Partial,
        phase,
        note,
        sub: &[],
    }
}

/// Partially available through direct viewport interaction (mouse), with no
/// discrete command behind it.
pub const fn builtin(label: &'static str, phase: u8, note: &'static str) -> NxItem {
    NxItem {
        label,
        command: None,
        status: Status::Partial,
        phase,
        note,
        sub: &[],
    }
}

/// Placeholder planned for roadmap `phase`.
pub const fn todo(label: &'static str, phase: u8) -> NxItem {
    NxItem {
        label,
        command: None,
        status: Status::Todo,
        phase,
        note: "",
        sub: &[],
    }
}

impl NxItem {
    /// Attach a note.
    pub const fn note(mut self, note: &'static str) -> Self {
        self.note = note;
        self
    }

    /// Attach Civil NX drop-down entries.
    pub const fn sub(mut self, sub: &'static [&'static str]) -> Self {
        self.sub = sub;
        self
    }
}

/// A ribbon panel (group) inside a tab.
#[derive(Debug, Clone, Copy)]
pub struct NxPanel {
    pub name: &'static str,
    pub items: &'static [NxItem],
}

/// One panel set of a tab.  Civil NX's *Load* and *Results* tabs switch
/// their panels with a *Load Type* / *Result Type* selector; every other
/// tab has a single unnamed mode.
#[derive(Debug, Clone, Copy)]
pub struct NxMode {
    /// Selector entry (empty for single-mode tabs).
    pub name: &'static str,
    pub panels: &'static [NxPanel],
}

/// A main ribbon tab.
#[derive(Debug, Clone, Copy)]
pub struct NxTab {
    pub name: &'static str,
    /// Work module the tab activates (drives the inspector / centre content).
    pub module: Option<WorkModule>,
    pub modes: &'static [NxMode],
}

impl NxTab {
    /// Whether the tab has a mode selector.
    pub fn has_modes(&self) -> bool {
        self.modes.len() > 1
    }

    /// Panels of mode `mode` (clamped).
    pub fn panels(&self, mode: usize) -> &'static [NxPanel] {
        self.modes
            .get(mode)
            .or(self.modes.first())
            .map_or(&[], |m| m.panels)
    }

    /// Every item of every mode.
    pub fn items(
        &self,
    ) -> impl Iterator<Item = (&'static NxMode, &'static NxPanel, &'static NxItem)> {
        self.modes.iter().flat_map(|m| {
            m.panels
                .iter()
                .flat_map(move |p| p.items.iter().map(move |i| (m, p, i)))
        })
    }
}

const fn panel(name: &'static str, items: &'static [NxItem]) -> NxPanel {
    NxPanel { name, items }
}

const fn mode(name: &'static str, panels: &'static [NxPanel]) -> NxMode {
    NxMode { name, panels }
}

const fn tab(name: &'static str, module: Option<WorkModule>, modes: &'static [NxMode]) -> NxTab {
    NxTab {
        name,
        module,
        modes,
    }
}

/// Index of the tab whose module is `module`, if any (the first match).
pub fn tab_for_module(module: WorkModule) -> Option<usize> {
    TABS.iter().position(|t| t.module == Some(module))
}

/// Index of the tab named `name`.
#[cfg_attr(not(debug_assertions), allow(dead_code))]
pub fn tab_named(name: &str) -> Option<usize> {
    TABS.iter().position(|t| t.name == name)
}

/// Counts of (done, partial, todo) items over the whole registry.
pub fn status_counts() -> (usize, usize, usize) {
    let mut c = (0, 0, 0);
    for t in TABS.iter().chain(std::iter::once(&FILE_MENU)) {
        for (_, _, i) in t.items() {
            match i.status {
                Status::Done => c.0 += 1,
                Status::Partial => c.1 += 1,
                Status::Todo => c.2 += 1,
            }
        }
    }
    c
}

/// Render the registry as the Markdown feature map table.
#[cfg_attr(not(test), allow(dead_code))]
pub fn to_markdown() -> String {
    let mut out = String::new();
    let (d, p, t) = status_counts();
    out.push_str(&format!(
        "> 由 `apps/viewport-poc/src/ui/nx/registry.rs` 生成：已实现 {d} · 部分 {p} · 占位 {t}（共 {}）。\n\n",
        d + p + t
    ));
    for tab in std::iter::once(&FILE_MENU).chain(TABS.iter()) {
        out.push_str(&format!("### {}\n\n", tab.name));
        out.push_str("| 面板 | 命令 | 状态 | 阶段 | 现有实现 / 说明 |\n|---|---|---|---|---|\n");
        for (m, p, i) in tab.items() {
            {
                let panel = if m.name.is_empty() {
                    p.name.to_string()
                } else {
                    format!("{} › {}", m.name, p.name)
                };
                let phase = if i.phase == 0 {
                    "—".to_string()
                } else {
                    format!("P{}", i.phase)
                };
                let mut note = String::new();
                if let Some(cmd) = i.command {
                    note.push_str(&format!("`{}`", cmd.id()));
                }
                if !i.note.is_empty() {
                    if !note.is_empty() {
                        note.push('；');
                    }
                    note.push_str(i.note);
                }
                if !i.sub.is_empty() {
                    if !note.is_empty() {
                        note.push('；');
                    }
                    note.push_str(&format!("子项：{}", i.sub.join(" / ")));
                }
                let cell = |s: &str| s.replace('|', "\\|");
                out.push_str(&format!(
                    "| {} | {} | {} | {} | {} |\n",
                    cell(&panel),
                    cell(i.label),
                    i.status.label(),
                    phase,
                    cell(&note)
                ));
            }
        }
        out.push('\n');
    }
    out
}

// ════════════════════════════════════════════════════════════════════════
// Registry data
// ════════════════════════════════════════════════════════════════════════

use super::p2::ModelOp as Op;
use super::p3::PropTool as Pt;
use super::p4::BoundaryTool as Bt;
use super::p5::LoadTool as Lt;
use super::p6::DynTool as Dt;
use super::p7::MovingTool as Mv;
use super::p8::StageTool as St;
use super::p9::PscTool as Ps;
use super::p10::CableTool as Cb;
use super::panes::TableKind;
use Command as C;
use WorkModule as M;
use viewport_poc::model::PresetModel;

#[path = "registry_data.rs"]
mod data;
pub use data::{FILE_MENU, TABS};

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    fn all_tabs() -> impl Iterator<Item = &'static NxTab> {
        std::iter::once(&FILE_MENU).chain(TABS.iter())
    }

    #[test]
    fn tabs_follow_civil_nx_order() {
        let names: Vec<_> = TABS.iter().map(|t| t.name).collect();
        assert_eq!(
            names,
            [
                "Project",
                "View",
                "Structure",
                "Node / Element",
                "Properties",
                "Boundary",
                "Load",
                "Analysis",
                "Results",
                "Pushover",
                "Design",
                "Rating",
                "Apps"
            ]
        );
    }

    #[test]
    fn every_tab_mode_and_panel_is_non_empty() {
        for t in all_tabs() {
            assert!(!t.modes.is_empty(), "{}", t.name);
            for m in t.modes {
                assert!(!m.panels.is_empty(), "{} {}", t.name, m.name);
                for p in m.panels {
                    assert!(!p.items.is_empty(), "{} {} {}", t.name, m.name, p.name);
                }
            }
        }
    }

    #[test]
    fn labels_are_unique_within_a_panel() {
        for t in all_tabs() {
            for m in t.modes {
                for p in m.panels {
                    let mut seen = HashSet::new();
                    for i in p.items {
                        assert!(
                            seen.insert(i.label),
                            "{} › {} › {}",
                            t.name,
                            p.name,
                            i.label
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn status_is_consistent_with_command_and_phase() {
        for t in all_tabs() {
            for (_, p, i) in t.items() {
                let at = format!("{} › {} › {}", t.name, p.name, i.label);
                match i.status {
                    Status::Done => {
                        assert!(i.command.is_some(), "{at}: done without command");
                        assert_eq!(i.phase, 0, "{at}");
                    }
                    Status::Partial => {
                        assert!(i.phase >= 1, "{at}");
                        assert!(!i.note.is_empty(), "{at}: partial needs a note");
                    }
                    Status::Todo => {
                        assert!(i.command.is_none(), "{at}");
                        assert!(i.phase >= 1, "{at}");
                    }
                }
            }
        }
    }

    #[test]
    fn every_wired_command_is_registered() {
        for t in all_tabs() {
            for (_, _, i) in t.items() {
                if let Some(cmd) = i.command {
                    // OpenTable / presets / backends are parameterised; check
                    // the id is well-formed instead of membership in ALL.
                    assert!(cmd.id().contains('.'), "{}", cmd.id());
                    assert!(!cmd.label().is_empty());
                }
            }
        }
    }

    #[test]
    fn tab_modules_resolve() {
        for m in [
            WorkModule::Model,
            WorkModule::Load,
            WorkModule::Analysis,
            WorkModule::Results,
        ] {
            let i = tab_for_module(m).expect("tab for module");
            assert_eq!(TABS[i].module, Some(m));
        }
        let (d, p, t) = status_counts();
        assert!(d > 0 && p > 0 && t > d + p);
    }

    #[test]
    fn markdown_lists_every_item() {
        let md = to_markdown();
        let rows = md
            .lines()
            .filter(|l| l.starts_with("| ") && !l.starts_with("| 面板"))
            .count();
        let (d, p, t) = status_counts();
        assert_eq!(rows, d + p + t);
    }

    /// Regenerate the feature map table:
    /// `NX_MAP_OUT=<file> cargo test -p viewport-poc dump_nx_feature_map -- --ignored`
    #[test]
    #[ignore]
    fn dump_nx_feature_map() {
        let out = std::env::var("NX_MAP_OUT").unwrap_or_else(|_| "nx_feature_map.md".into());
        std::fs::write(&out, to_markdown()).expect("write map");
    }
}
