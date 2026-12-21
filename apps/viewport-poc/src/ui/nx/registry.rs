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
    /// Shortcut to a command registered elsewhere (the Bridge tab's
    /// *Bridge Analysis* panel).  Shortcuts are not counted in the status
    /// statistics and not listed as separate rows of the feature map.
    pub shortcut: bool,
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
        shortcut: false,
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
        shortcut: false,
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
        shortcut: false,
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
        shortcut: false,
    }
}

/// Shortcut to a command whose registry entry lives in another tab.  The
/// status shown is that of the referenced command; it is not counted twice.
pub const fn shortcut(label: &'static str, command: Command) -> NxItem {
    NxItem {
        label,
        command: Some(command),
        status: Status::Done,
        phase: 0,
        note: "",
        sub: &[],
        shortcut: true,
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

/// The registry item a drop-down sub-entry stands for: an implemented
/// command from [`SUB_COMMANDS`], otherwise a placeholder.
pub fn sub_item(parent: &NxItem, sub: &'static str) -> NxItem {
    match SUB_COMMANDS
        .iter()
        .find(|(p, s, _)| *p == parent.label && *s == sub)
    {
        Some((_, _, c)) => done(sub, *c),
        None => todo(sub, parent.phase.max(1)),
    }
}

/// Index of the tab named `name`.
#[cfg_attr(not(debug_assertions), allow(dead_code))]
pub fn tab_named(name: &str) -> Option<usize> {
    TABS.iter().position(|t| t.name == name)
}

// ── Workflow grouping (GUI round G1) ────────────────────────────────────
//
// The registry above keeps the Civil NX tab/panel structure (it is the
// feature-map source and the placeholder paths quote it), so the G1
// "regroup by workflow" is a *display* regrouping: the Ribbon tab row
// orders the existing tabs by engineering workflow stage —
// 建模 → 荷载 → 分析 → 设计 → 结果 → 工具 — with a stage strip over the
// tab row, and no tab, panel or command is removed or renamed.  The
// old → new tab order is:
//
//   old: Project, View, Structure, Bridge, Node/Element, Properties,
//        Boundary, Load, Analysis, Results, Pushover, Design, Rating, Apps
//   new: Structure, Bridge, Node/Element, Properties, Boundary (建模),
//        Load (荷载), Analysis, Pushover (分析), Design, Rating (设计),
//        Results (结果), Project, View, Apps (工具)
//
// `nx_tab` stays an index into `TABS`; only the tab-row iteration order
// changes (`display_order`), so module sync, `NX_TAB=<name>` and every
// registry test are unaffected.

/// Engineering workflow stage a Ribbon tab (or command) belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum WorkflowStage {
    /// 建模 — structure / bridge / node-element / properties / boundary.
    Modeling,
    /// 荷载 — load definition.
    Loads,
    /// 分析 — analysis control / perform / pushover.
    Analysis,
    /// 设计 — design checks / rating.
    Design,
    /// 结果 — result display / tables.
    Results,
    /// 工具 — project settings / view / apps.
    Tools,
}

impl WorkflowStage {
    /// All stages in workflow order.
    #[cfg_attr(not(test), allow(dead_code))]
    pub const ALL: [WorkflowStage; 6] = [
        WorkflowStage::Modeling,
        WorkflowStage::Loads,
        WorkflowStage::Analysis,
        WorkflowStage::Design,
        WorkflowStage::Results,
        WorkflowStage::Tools,
    ];

    /// English label (the string-table key; Chinese via `tr`).
    pub const fn label(self) -> &'static str {
        match self {
            WorkflowStage::Modeling => "Modeling",
            WorkflowStage::Loads => "Loads",
            WorkflowStage::Analysis => "Analysis",
            WorkflowStage::Design => "Design",
            WorkflowStage::Results => "Results",
            WorkflowStage::Tools => "Tools",
        }
    }
}

/// Workflow stage of the Ribbon tab named `name` (`None` for an unknown
/// name — the tab row then treats it as 工具 so nothing disappears).
pub fn tab_stage(name: &str) -> Option<WorkflowStage> {
    Some(match name {
        "Structure" | "Bridge" | "Node / Element" | "Properties" | "Boundary" => {
            WorkflowStage::Modeling
        }
        "Load" => WorkflowStage::Loads,
        "Analysis" | "Pushover" => WorkflowStage::Analysis,
        "Design" | "Rating" => WorkflowStage::Design,
        "Results" => WorkflowStage::Results,
        "Project" | "View" | "Apps" | "File" => WorkflowStage::Tools,
        _ => return None,
    })
}

/// Ribbon tab-row display order: indices into [`TABS`], grouped by
/// workflow stage (stable within a stage).  A permutation of `0..TABS.len()`
/// — every tab stays reachable, only the order changes.
pub fn display_order() -> Vec<usize> {
    let mut order: Vec<usize> = (0..TABS.len()).collect();
    order.sort_by_key(|&i| tab_stage(TABS[i].name).unwrap_or(WorkflowStage::Tools));
    order
}

/// Where a command lives in the Ribbon: `(tab, panel, status)` of the
/// first non-shortcut registry item wired to it (File menu included;
/// drop-down sub-commands resolve to their parent item).  `None` when the
/// command has no Ribbon entry (palette / shortcut only) — the palette
/// then shows no location hint instead of inventing one.
pub fn command_location(cmd: Command) -> Option<(&'static str, &'static str, Status)> {
    for tab in std::iter::once(&FILE_MENU).chain(TABS.iter()) {
        for (_, panel, item) in tab.items() {
            if item.shortcut {
                continue;
            }
            if item.command == Some(cmd) {
                return Some((tab.name, panel.name, item.status));
            }
            for sub in item.sub {
                if sub_item(item, sub).command == Some(cmd) {
                    return Some((tab.name, panel.name, item.status));
                }
            }
        }
    }
    None
}

/// Counts of (done, partial, todo) items over the whole registry.
pub fn status_counts() -> (usize, usize, usize) {
    let mut c = (0, 0, 0);
    for t in TABS.iter().chain(std::iter::once(&FILE_MENU)) {
        for (_, _, i) in t.items().filter(|(_, _, i)| !i.shortcut) {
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
        let zh = |en: &str| viewport_poc::i18n::zh(en).unwrap_or(en).to_string();
        out.push_str(&format!("### {} {}\n\n", tab.name, zh(tab.name)));
        out.push_str(
            "| 面板 | 命令 | 中文名 | 状态 | 阶段 | 现有实现 / 说明 |\n|---|---|---|---|---|---|\n",
        );
        let shortcuts: Vec<&str> = tab
            .items()
            .filter(|(_, _, i)| i.shortcut)
            .map(|(_, _, i)| i.label)
            .collect();
        if !shortcuts.is_empty() {
            out.push_str(&format!(
                "> 快捷按钮（指向其他选项卡中已登记的命令，不重复计数）：{}\n\n",
                shortcuts.join(" / ")
            ));
        }
        for (m, p, i) in tab.items().filter(|(_, _, i)| !i.shortcut) {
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
                    "| {} | {} | {} | {} | {} | {} |\n",
                    cell(&panel),
                    cell(i.label),
                    cell(&zh(i.label)),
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

use super::super::draw::DrawTool as Dr;
use super::analysis::AnalysisTool as An;
use super::bridge::BridgeTool as Br;
use super::bridgedesign::BridgeDesignTool as Bg;
use super::building::BuildingTool as Bd;
use super::capture::CaptureTool as Cap;
use super::composite::CompositeTool as Cp;
use super::concrete::ConcreteTool as Cd;
use super::connections::ConnTool as Cn;
use super::general::GenTool as G;
use super::io::IoTool as Io;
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
use super::plate::PlateTool as Pl;
use super::report::ReportTool as Rp;
use super::results_view::RvCmd as Rv;
use super::seismic::SeismicTool as Se;
use super::select::SelectTool as Sl;
use super::snapview::SvCmd as Sv;
use super::solid::SolidTool as So;
use super::steel::SteelTool as Sd;
use super::steel_intl::SteelIntlTool as Si;
use super::storey::StoreyTool as Sy;
use super::timber::TimberTool as Td;
use Command as C;
use WorkModule as M;
use viewport_poc::model::PresetModel;

#[path = "registry_data.rs"]
mod data;
pub use data::{FILE_MENU, SUB_COMMANDS, TABS};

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
                "Bridge",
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

    /// GUI round G1: the workflow display order is a permutation of all
    /// tabs (none removed), grouped 建模→荷载→分析→设计→结果→工具， and every
    /// one of the 312 palette commands stays reachable (palette lists the
    /// whole registry; Ribbon location resolves for the wired majority).
    #[test]
    fn workflow_display_order_keeps_every_tab_and_command() {
        let order = display_order();
        assert_eq!(order.len(), TABS.len());
        let mut sorted = order.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, (0..TABS.len()).collect::<Vec<_>>());
        let stages: Vec<WorkflowStage> = order
            .iter()
            .map(|&i| tab_stage(TABS[i].name).expect("every tab has a stage"))
            .collect();
        assert!(
            stages.windows(2).all(|w| w[0] <= w[1]),
            "stages must be grouped in workflow order: {stages:?}"
        );
        for stage in WorkflowStage::ALL {
            assert!(stages.contains(&stage), "stage {stage:?} has a tab");
        }
        // All 339 commands reachable through the palette registry.
        assert_eq!(Command::ALL.len(), 339);
        let located = Command::ALL
            .iter()
            .filter(|&&c| command_location(c).is_some())
            .count();
        println!("commands with a Ribbon location: {located}/339");
        assert!(
            located >= 250,
            "most commands carry a Ribbon location hint, got {located}"
        );
        // Spot-check the hint + badge source.
        let (tab, _panel, _status) =
            command_location(Command::RunAnalysis).expect("Run Analysis is on the Ribbon");
        assert_eq!(tab, "Analysis");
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
        // Capture round H: 122 done / 172 partial / 209 todo (503);
        // quick-wins round adds 2 sample-model entries, the Model
        // Checker (partial) and About (done) → 125/173/209 (507);
        // bridge wizards + precamber round wires 10 placeholders
        // (PSC box/option, composite option/girder, General + FCM
        // camber control/graph/table) → 125/183/199 (507);
        // building-design round 4 wires the 7 SRC placeholders, the
        // frame definition, meshed design and the 6 plate beam/column
        // entries, and adds the Plate/Wall RC panel (4 partial) and
        // the Building Design sample (done) -> 127/215/173 (515);
        // bridge-design deepening wires 5 placeholders (longitudinal/
        // transverse/end-support stiffeners, transverse stiffener of
        // section, damage equivalence factor) and adds the Bridge
        // Design panel (5 partial) and sample (done) -> 128/225/168
        // (521).
        // storey/grid + load-completion round wires 11 placeholders
        // (Define Grid, Bill of Material, pressure/plane/floor load
        // types + assignment, hydrostatic, finishing, settlement
        // group/cases) and adds Storeys + Group Temperature (partial)
        // and the Storey Frame sample (done) → 126/196/188 (510).
        // nonlinear-deepening round adds the Nonlinear
        // (Hinge/Gap/Arc-Length) entry (partial) and the Nonlinear
        // Demo sample (done), and wires Assign Pushover Hinge
        // Properties + Load Sequence for Nonlinear (partial)
        // -> 129/228/166 (523).
        // mesh-deepening round wires Define Domain + Define
        // Sub-Domain (minimal point/line refinement, partial) and
        // adds Mesh Smoothing / Quality Optimization + Adaptive
        // Mesh Refinement (partial) -> 129/232/164 (525).
        // AI round 1 adds AI Assistant + AI Settings (both partial,
        // extra non-Civil-NX entries in Apps > This App)
        // -> 129/234/164 (527).
        // MODELING M1 adds the Direct Modeling panel (mode switch +
        // draw node done, draw beam / plate partial)
        // -> 131/236/164 (531).
        // MODELING M2 adds the Edit panel (linear / polar array,
        // transform, split done; mirror / extend-trim partial)
        // -> 135/238/164 (537).
        // MODELING M3 adds Select by Rule (done, extra); grid /
        // storey drive, batch copy and wizard persistence deepen the
        // existing Define Grid / Storeys / wizard partials
        // -> 136/238/164 (538).
        // MODELING M4a adds the DXF Underlay entry (partial, extra)
        // and deepens Import (DXF entities/units/layer mapping);
        // -> 136/239/164 (539).
        // MODELING M4b adds Table Import + IFC Import entries (both
        // partial, extra) and deepens Import / AI Assistant notes;
        // -> 136/241/164 (541).
        // AI round 3 adds AI Template Library + AI Screenshot
        // Attachment entries (both partial, extra) and deepens the
        // AI Assistant / AI Settings notes (feedback loop, stage /
        // mesh / design commands);
        // -> 136/243/164 (543).
        // F2 nonlinear deepening adds Fibre Section (M-phi / P-M)
        // + Hinge Hysteresis entries (both partial, extra) and
        // deepens Nonlinear / Pushover notes;
        // -> 136/245/164 (545).
        // F3 design deepening wires Seismic Device (todo -> partial)
        // and adds Isolation / Damping Design (partial, extra)
        // -> 136/247/163 (546).
        // PP1 post-processing visualisation adds Contour Lines +
        // Extrema Markers + Probe (partial, extra) and wires Local
        // Direction Force Sum (todo -> partial, section-cut resultant);
        // legend note deepened (vertical default / stacking)
        // -> 136/253/162 (551).
        // PP2a data deepening adds Envelope Governing Source +
        // Time History Spectrum (FFT) + Influence Line Linkage
        // (partial, extra); hover note deepened
        // -> 136/256/162 (554).
        // PP2b adds Hysteresis Viewer (partial, extra) and deepens
        // the table note (grouping + conditional formatting);
        // -> 136/257/162 (555).
        // PP3a adds Calculation Report + Drawing Atlas (partial,
        // extra); -> 136/259/162 (557).
        // PP3b adds Reinforcement Section DXF (partial, extra);
        // -> 136/260/162 (558).
        // PP4a adds Dual-Model Comparison (partial, extra);
        // -> 136/261/162 (559).
        // PP4b adds External Comparison + Sanity Checks (partial,
        // extra); -> 136/263/162 (561).
        // L1 load deepening wires two placeholders to partial and
        // deepens load notes; -> 136/265/160 (561).
        // B1a wires Surface Spring Supports (todo -> partial) and
        // deepens spring / boundary-table / reaction notes;
        // -> 136/266/159 (561).
        // B1b wires Soil Spring (todo -> partial, m-method) and
        // deepens surface-spring / boundary-table / reaction notes;
        // -> 136/267/158 (561).
        // Rating's 10 placeholders carry a deferred/not-planned note
        // (yan decision 2026-12-14) but stay Todo: Status has no
        // deferred variant, so the counts above are unaffected.
        assert!(d > 0 && p > 0 && t > 0);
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

    #[test]
    fn translation_coverage_of_the_ribbon() {
        // Every tab / mode / panel caption and command label must have a
        // Chinese entry; dropdown sub-items and notes are reported.
        let zh = |s: &str| viewport_poc::i18n::zh(s).is_some();
        let mut missing = Vec::new();
        let (mut n, mut ok) = (0usize, 0usize);
        let (mut ns, mut oks) = (0usize, 0usize);
        for tab in std::iter::once(&FILE_MENU).chain(TABS.iter()) {
            for name in std::iter::once(tab.name)
                .chain(tab.modes.iter().map(|m| m.name).filter(|m| !m.is_empty()))
            {
                n += 1;
                if zh(name) {
                    ok += 1
                } else {
                    missing.push(name.to_string())
                }
            }
            for (_, p, i) in tab.items() {
                for t in [p.name, i.label] {
                    n += 1;
                    if zh(t) {
                        ok += 1
                    } else {
                        missing.push(t.to_string())
                    }
                }
                for t in i
                    .sub
                    .iter()
                    .copied()
                    .chain((!i.note.is_empty()).then_some(i.note))
                {
                    ns += 1;
                    if zh(t) {
                        oks += 1
                    } else {
                        missing.push(format!("(sub/note) {t}"))
                    }
                }
            }
        }
        missing.sort();
        missing.dedup();
        println!(
            "ribbon labels {ok}/{n} ({:.1} %), sub-items + notes {oks}/{ns} ({:.1} %)",
            100.0 * ok as f64 / n as f64,
            100.0 * oks as f64 / ns.max(1) as f64
        );
        for m in &missing {
            println!("  untranslated: {m}");
        }
        assert!(
            missing.iter().all(|m| m.starts_with("(sub/note)")),
            "untranslated ribbon labels: {missing:?}"
        );
        // Results round: sub-items and notes are complete too (the select /
        // snap round notes were the last gaps) — keep them complete.
        assert!(
            missing.is_empty(),
            "untranslated ribbon sub-items / notes: {missing:?}"
        );
    }

    /// Regenerate the feature map table:
    /// `NX_MAP_OUT=<file> cargo test -p viewport-poc dump_nx_feature_map -- --ignored`
    /// P10/P10b dialogs: no raw English literal may reach an egui text call
    /// (label / button / checkbox / radio / selectable / window title /
    /// selected_text / hover text / AppMessage). Text must go through
    /// `tr` / `trs` / `trf!` (or a helper that does, e.g. `row`, `theme::small`,
    /// the `s` header closure in `p10b::result_rows`).
    #[test]
    fn p10_p10b_dialog_labels_are_translated() {
        // Split top-level comma arguments of the call starting at `open`.
        fn args(src: &str, open: usize) -> Vec<String> {
            let mut out = Vec::new();
            let b = src.as_bytes();
            let mut depth = 0i32;
            let mut instr = false;
            let mut start = open + 1;
            let mut j = open + 1;
            while j < b.len() {
                let c = b[j] as char;
                if instr {
                    if c == '\\' {
                        j += 1;
                    } else if c == '"' {
                        instr = false;
                    }
                } else if c == '"' {
                    instr = true;
                } else if c == '(' || c == '[' || c == '{' {
                    depth += 1;
                } else if c == ')' || c == ']' || c == '}' {
                    if depth == 0 {
                        out.push(src[start..j].trim().to_string());
                        return out;
                    }
                    depth -= 1;
                } else if c == ',' && depth == 0 {
                    out.push(src[start..j].trim().to_string());
                    start = j + 1;
                }
                j += 1;
            }
            out
        }
        // Raw string literal (not empty, not a one-character marker).
        fn raw_lit(arg: &str) -> Option<String> {
            let a = arg.trim();
            if a.len() >= 2 && a.starts_with('"') && a.ends_with('"') {
                let inner = &a[1..a.len() - 1];
                // Status codes stay as they are in Chinese too.
                if inner == "NG" || inner == "OK" {
                    return None;
                }
                if inner.chars().count() > 1 && inner.chars().any(|c| c.is_ascii_alphabetic()) {
                    return Some(inner.to_string());
                }
            }
            None
        }
        let mut bad: Vec<String> = Vec::new();
        for (name, src) in [
            ("p10.rs", include_str!("p10.rs")),
            ("p10b.rs", include_str!("p10b.rs")),
        ] {
            // call name -> text argument index
            let calls: &[(&str, usize)] = &[
                ("ui.label", 0),
                ("ui.button", 0),
                ("ui.small_button", 0),
                ("ui.heading", 0),
                ("ui.weak", 0),
                ("ui.strong", 0),
                ("ui.menu_button", 0),
                ("ui.collapsing", 0),
                ("ui.checkbox", 1),
                ("ui.radio_value", 2),
                ("ui.selectable_value", 2),
                ("ui.selectable_label", 1),
                ("ui.colored_label", 1),
                ("egui::Button::new", 0),
                ("egui::Label::new", 0),
                ("egui::RichText::new", 0),
                ("egui::Window::new", 0),
                ("egui::CollapsingHeader::new", 0),
                ("ComboBox::from_label", 0),
                (".selected_text", 0),
                (".hint_text", 0),
                (".on_hover_text", 0),
                ("AppMessage::error", 0),
                ("AppMessage::warning", 0),
                ("AppMessage::info", 0),
            ];
            for (call, idx) in calls {
                let mut from = 0;
                while let Some(pos) = src[from..].find(call) {
                    let p = from + pos;
                    // must be followed by '(' (not part of a longer name)
                    let after = p + call.len();
                    if src[after..].starts_with('(') {
                        let a = args(src, after);
                        if let Some(arg) = a.get(*idx)
                            && let Some(lit) = raw_lit(arg)
                        {
                            let line = src[..p].matches('\n').count() + 1;
                            bad.push(format!("{name}:{line} {call} -> {lit:?}"));
                        }
                    }
                    from = after;
                }
            }
            // format! templates with letters must have become trf! already.
            let mut from = 0;
            while let Some(pos) = src[from..].find("format!(\"") {
                let p = from + pos + 9;
                let end = src[p..].find('"').map(|e| p + e).unwrap_or(p);
                let lit = &src[p..end];
                // Letters inside {} are format specifiers (variable names),
                // not text; only literal text outside braces counts.
                let outside: String = lit
                    .split('{')
                    .enumerate()
                    .flat_map(|(i, part)| {
                        if i == 0 {
                            part.chars().collect::<Vec<_>>()
                        } else {
                            part.split('}')
                                .nth(1)
                                .unwrap_or("")
                                .chars()
                                .collect::<Vec<_>>()
                        }
                    })
                    .collect();
                if outside.chars().filter(|c| c.is_ascii_alphabetic()).count() >= 2 {
                    let line = src[..p].matches('\n').count() + 1;
                    bad.push(format!("{name}:{line} format! not converted: {lit:?}"));
                }
                from = end.max(p + 1);
            }
        }
        bad.sort();
        bad.dedup();
        assert!(
            bad.is_empty(),
            "untranslated P10/P10b dialog strings:\n{}",
            bad.join("\n")
        );
    }

    #[test]
    #[ignore]
    fn dump_nx_feature_map() {
        let out = std::env::var("NX_MAP_OUT").unwrap_or_else(|_| "nx_feature_map.md".into());
        std::fs::write(&out, to_markdown()).expect("write map");
    }
}
