//! MIDAS Gen NX-style **Tree Menu** — the operation model.
//!
//! Gen NX drives the workflow from a tabbed tree: *Menu Tree* (the modelling →
//! analysis → design procedure; invoking an item runs the matching command),
//! *Tables Tree*, *Group Tree* and *Works Tree* (entity selection).  This
//! module adds that surface to the left Project panel: a compact tab strip
//! over four bodies.
//!
//! Switching tabs is pure view state — it never mutates the model, the
//! selection or the analysis.
//!
//! Every executable Menu-Tree item dispatches an existing [`Command`] through
//! [`ViewportApp::execute_command`] — the same single execution path as the
//! menu bar and the command palette.  Items whose feature is not implemented
//! yet are honest **placeholders**: disabled, with a "占位 / placeholder" hint,
//! so the workflow shape is visible without faking behaviour.

use egui;

use viewport_poc::display::ResultViewMode;
use viewport_poc::i18n::{t, Lang};

use super::commands::Command;
use super::module::WorkModule;
use super::section::PropertiesPane;
use super::table_window::TableKind;
use super::theme;
use crate::ViewportApp;

/// The four Tree-Menu tabs (MIDAS Gen NX order).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TreeTab {
    /// Modelling → analysis → design procedure (default).
    #[default]
    Menu,
    /// Input / result tables grouped by category.
    Tables,
    /// User-defined structure / boundary / load groups.
    Group,
    /// Entity selection tree (the former Model Explorer).
    Works,
}

impl TreeTab {
    /// All tabs in strip order.
    pub const ALL: [TreeTab; 4] = [
        TreeTab::Menu,
        TreeTab::Tables,
        TreeTab::Group,
        TreeTab::Works,
    ];

    /// i18n key for the tab label.
    pub const fn key(self) -> &'static str {
        match self {
            TreeTab::Menu => "tree.tab.menu",
            TreeTab::Tables => "tree.tab.tables",
            TreeTab::Group => "tree.tab.group",
            TreeTab::Works => "tree.tab.works",
        }
    }

    /// Localised tab label.
    pub fn label(self, lang: Lang) -> &'static str {
        t(lang, self.key())
    }

    /// Stable index, mirroring
    /// [`RightPanelMode`](super::inspector::RightPanelMode).
    pub const fn index(self) -> u8 {
        match self {
            TreeTab::Menu => 0,
            TreeTab::Tables => 1,
            TreeTab::Group => 2,
            TreeTab::Works => 3,
        }
    }

    /// Resolve a persisted index back to a tab; an unset or out-of-range value
    /// falls back to the default tab.
    pub const fn from_index(index: Option<u8>) -> Self {
        match index {
            Some(1) => TreeTab::Tables,
            Some(2) => TreeTab::Group,
            Some(3) => TreeTab::Works,
            _ => TreeTab::Menu,
        }
    }
}

impl ViewportApp {
    /// Switch the left Tree-Menu tab.
    ///
    /// Pure view state: the model, the selection and the analysis result are
    /// left untouched, so switching tabs can never mutate the project.
    pub(crate) fn set_left_tree_tab(&mut self, tab: TreeTab) {
        self.left_tree_tab = tab;
    }
}

/// What a Tree-Menu leaf does when invoked.
#[derive(Debug, Clone, Copy)]
pub(crate) enum MenuAction {
    /// Run an existing command through the single execution path.
    Command(Command),
    /// Open the Task Pane Table Window on a table (MIDAS Gen NX Task Pane).
    Table(TableKind),
    /// Open the Properties inspector module on one of its panes (材料 / 截面).
    PropertiesPane(PropertiesPane),
    /// Honest placeholder: the feature is not implemented yet.
    None,
}

/// One leaf of a Tree Menu: a command, a table, or an honest placeholder.
#[derive(Debug)]
pub(crate) struct MenuItem {
    pub zh: &'static str,
    pub en: &'static str,
    pub hint_zh: &'static str,
    pub hint_en: &'static str,
    /// What invoking this leaf does.
    pub action: MenuAction,
}

/// One collapsible group of a Tree Menu.
#[derive(Debug)]
pub(crate) struct MenuGroup {
    pub zh: &'static str,
    pub en: &'static str,
    pub items: &'static [MenuItem],
}

/// A runnable leaf.
const fn cmd(
    zh: &'static str,
    en: &'static str,
    hint_zh: &'static str,
    hint_en: &'static str,
    command: Command,
) -> MenuItem {
    MenuItem {
        zh,
        en,
        hint_zh,
        hint_en,
        action: MenuAction::Command(command),
    }
}

/// A leaf that opens the Task Pane Table Window on `kind`.
const fn tbl(
    zh: &'static str,
    en: &'static str,
    hint_zh: &'static str,
    hint_en: &'static str,
    kind: TableKind,
) -> MenuItem {
    MenuItem {
        zh,
        en,
        hint_zh,
        hint_en,
        action: MenuAction::Table(kind),
    }
}

/// A leaf that opens the Properties inspector module on a specific pane.
const fn pane(
    zh: &'static str,
    en: &'static str,
    hint_zh: &'static str,
    hint_en: &'static str,
    pane: PropertiesPane,
) -> MenuItem {
    MenuItem {
        zh,
        en,
        hint_zh,
        hint_en,
        action: MenuAction::PropertiesPane(pane),
    }
}

/// A placeholder leaf (feature not implemented yet).
const fn todo(
    zh: &'static str,
    en: &'static str,
    hint_zh: &'static str,
    hint_en: &'static str,
) -> MenuItem {
    MenuItem {
        zh,
        en,
        hint_zh,
        hint_en,
        action: MenuAction::None,
    }
}

/// A group of leaves.
const fn grp(zh: &'static str, en: &'static str, items: &'static [MenuItem]) -> MenuGroup {
    MenuGroup { zh, en, items }
}

/// The **Menu Tree**: the modelling → analysis → design procedure.
pub(crate) const MENU_TREE: &[MenuGroup] = &[
    grp(
        "结构",
        "Structure",
        &[
            todo(
                "结构类型…",
                "Structure Type…",
                "占位：结构体系 / 层数据",
                "Placeholder: structure system / storey data",
            ),
            pane(
                "材料特性",
                "Material Properties",
                "打开特性模块的材料编辑器",
                "Open the material editor in the Properties module",
                PropertiesPane::Material,
            ),
            pane(
                "截面特性",
                "Section Properties",
                "打开特性模块的截面编辑器",
                "Open the section editor in the Properties module",
                PropertiesPane::Section,
            ),
        ],
    ),
    grp(
        "几何",
        "Geometry",
        &[
            cmd(
                "节点 / 单元",
                "Nodes / Elements",
                "转到模型模块编辑几何",
                "Edit geometry in the Model module",
                Command::SwitchModule(WorkModule::Model),
            ),
            todo(
                "建立单元…",
                "Create Elements…",
                "占位：按网格 / 复制生成单元",
                "Placeholder: generate elements",
            ),
        ],
    ),
    grp(
        "边界",
        "Boundary",
        &[
            cmd(
                "支承…",
                "Supports…",
                "在所选节点加支承",
                "Add a support at the selected node",
                Command::AddSupport,
            ),
            cmd(
                "弹性连接…",
                "Elastic Links…",
                "在所选节点间添加弹性连接",
                "Add an elastic link between selected nodes",
                Command::AddElasticLink,
            ),
        ],
    ),
    grp(
        "荷载",
        "Load",
        &[
            cmd(
                "静力荷载工况",
                "Static Load Cases",
                "转到荷载模块",
                "Open the Load module",
                Command::SwitchModule(WorkModule::Load),
            ),
            cmd(
                "节点荷载…",
                "Nodal Loads…",
                "在所选节点加荷载",
                "Add a nodal load",
                Command::AddNodeLoad,
            ),
            cmd(
                "单元荷载…",
                "Element Loads…",
                "在所选构件加荷载",
                "Add a member load",
                Command::AddMemberLoad,
            ),
            todo(
                "自重…",
                "Self Weight…",
                "占位：按密度自动加载",
                "Placeholder: self-weight from density",
            ),
            cmd(
                "荷载组合…",
                "Load Combinations…",
                "转到荷载组合",
                "Open load combinations",
                Command::SwitchModule(WorkModule::Load),
            ),
        ],
    ),
    grp(
        "分析",
        "Analysis",
        &[
            cmd(
                "运行分析",
                "Run Analysis",
                "求解当前模型",
                "Solve the model",
                Command::RunAnalysis,
            ),
            cmd(
                "分析选项…",
                "Analysis Options…",
                "转到分析模块",
                "Open the Analysis module",
                Command::SwitchModule(WorkModule::Analysis),
            ),
        ],
    ),
    grp(
        "结果",
        "Results",
        &[
            cmd(
                "变形",
                "Deformed Shape",
                "显示变形形状",
                "Show the deformed shape",
                Command::ResultMode(ResultViewMode::Deformed),
            ),
            cmd(
                "位移",
                "Displacements",
                "显示节点位移",
                "Show nodal displacements",
                Command::ResultMode(ResultViewMode::Displacement),
            ),
            cmd(
                "云图",
                "Contour",
                "显示位移云图（分级）",
                "Show banded displacement contour",
                Command::ResultMode(ResultViewMode::Contour),
            ),
            cmd(
                "反力",
                "Reactions",
                "显示支座反力",
                "Show support reactions",
                Command::ResultMode(ResultViewMode::Reaction),
            ),
            cmd(
                "内力",
                "Member Forces",
                "显示构件端内力",
                "Show member end forces",
                Command::ResultMode(ResultViewMode::MemberEndForces),
            ),
        ],
    ),
    grp(
        "设计",
        "Design",
        &[
            cmd(
                "钢结构设计",
                "Steel Design",
                "打开设计模块，进行钢构件验算",
                "Open the Design module for steel member checks",
                Command::SwitchModule(WorkModule::Design),
            ),
            cmd(
                "混凝土设计",
                "Concrete Design",
                "打开设计模块，进行混凝土构件验算",
                "Open the Design module for concrete member checks",
                Command::SwitchModule(WorkModule::Design),
            ),
        ],
    ),
    grp(
        "工具",
        "Tools",
        &[cmd(
            "截面特性计算器",
            "Section Property Calculator",
            "打开截面特性计算器",
            "Open the section property calculator",
            Command::ShowCalculator,
        )],
    ),
];

/// The **Tables Tree**: input / result / design / query tables.
pub(crate) const TABLES_TREE: &[MenuGroup] = &[
    grp(
        "结构",
        "Structure",
        &[
            tbl(
                "节点表",
                "Node Table",
                "打开节点坐标表",
                "Open the node-coordinate table",
                TableKind::Nodes,
            ),
            tbl(
                "单元表",
                "Element Table",
                "打开单元连接表",
                "Open the element-connectivity table",
                TableKind::Elements,
            ),
            tbl(
                "支承表",
                "Support Table",
                "打开支承条件表",
                "Open the support table",
                TableKind::Supports,
            ),
            tbl(
                "荷载表",
                "Load Table",
                "打开荷载输入表",
                "Open the load table",
                TableKind::Loads,
            ),
            tbl(
                "连接单元表",
                "Connectors Table",
                "打开弹性连接 / 接地弹簧表",
                "Open the elastic-link / grounded-spring table",
                TableKind::Connectors,
            ),
            todo(
                "材料 / 截面表…",
                "Material / Section Tables…",
                "占位：输入数据表",
                "Placeholder: input tables",
            ),
        ],
    ),
    grp(
        "结果",
        "Result",
        &[
            tbl(
                "位移表",
                "Displacement Table",
                "打开节点位移表",
                "Open the displacement table",
                TableKind::Displacements,
            ),
            tbl(
                "反力表",
                "Reaction Table",
                "打开支座反力表",
                "Open the reaction table",
                TableKind::Reactions,
            ),
            tbl(
                "内力表",
                "Member Force Table",
                "打开构件内力表",
                "Open the member-force table",
                TableKind::MemberForces,
            ),
        ],
    ),
    grp(
        "设计",
        "Design",
        &[
            tbl(
                "钢构件验算表",
                "Steel Check Table",
                "打开钢构件验算结果表",
                "Open the steel member check table",
                TableKind::SteelDesign,
            ),
            tbl(
                "混凝土验算表",
                "Concrete Check Table",
                "打开混凝土构件验算结果表",
                "Open the concrete member check table",
                TableKind::ConcreteDesign,
            ),
        ],
    ),
    grp(
        "查询",
        "Query",
        &[todo(
            "单元详细结果…",
            "Element Detail…",
            "占位：查询表",
            "Placeholder: query tables",
        )],
    ),
];

/// The **Group Tree**: user-defined groups (placeholder).
pub(crate) const GROUP_TREE: &[MenuGroup] = &[grp(
    "组",
    "Groups",
    &[
        todo(
            "结构组…",
            "Structure Groups…",
            "占位：按结构分组",
            "Placeholder: structure groups",
        ),
        todo(
            "边界组…",
            "Boundary Groups…",
            "占位：按边界分组",
            "Placeholder: boundary groups",
        ),
        todo(
            "荷载组…",
            "Load Groups…",
            "占位：按荷载分组",
            "Placeholder: load groups",
        ),
    ],
)];

/// Localise a Tree-Menu label.
fn pick(lang: Lang, zh: &'static str, en: &'static str) -> &'static str {
    match lang {
        Lang::Zh => zh,
        Lang::En => en,
    }
}

/// Draw the Tree Menu: the tab strip plus the active tab's body.
pub(crate) fn show_tree_menu(app: &mut ViewportApp, ui: &mut egui::Ui) {
    ui.horizontal_wrapped(|ui| {
        // Compact cells with a small font, so all four tabs stay on one strip
        // inside the narrow Project panel (MIDAS Gen NX keeps the tree tabs on
        // a single row); the labels are short for the same reason.
        ui.spacing_mut().item_spacing.x = 2.0;
        ui.spacing_mut().button_padding.x = 4.0;
        for tab in TreeTab::ALL {
            let selected = app.left_tree_tab == tab;
            if ui
                .add(egui::SelectableLabel::new(
                    selected,
                    theme::small(tab.label(app.lang)),
                ))
                .clicked()
            {
                app.set_left_tree_tab(tab);
            }
        }
    });
    ui.separator();
    match app.left_tree_tab {
        TreeTab::Menu => show_command_tree(app, ui, MENU_TREE),
        TreeTab::Tables => show_command_tree(app, ui, TABLES_TREE),
        TreeTab::Group => show_command_tree(app, ui, GROUP_TREE),
        TreeTab::Works => super::tree::show_works_tree(app, ui),
    }
}

/// Render one command tree (Menu / Tables / Group): collapsible groups of
/// command buttons.
///
/// Whether a Menu Tree leaf reflects the currently active module (and, for the
/// Properties panes, the active pane).
///
/// The Menu Tree is the workflow switcher for the right-hand inspector, so the
/// leaf that drives the active module / pane is drawn as **selected** —
/// clicking it is never a silent no-op: the left tree and the right inspector
/// visibly track the same target.
fn item_is_active(action: MenuAction, module: WorkModule, pane: PropertiesPane) -> bool {
    match action {
        MenuAction::Command(Command::SwitchModule(m)) => m == module,
        MenuAction::PropertiesPane(p) => module == WorkModule::Properties && p == pane,
        _ => false,
    }
}

/// Executable items dispatch through the single execution path
/// ([`ViewportApp::execute_command`]); placeholder items are disabled with an
/// honest hint.
fn show_command_tree(app: &mut ViewportApp, ui: &mut egui::Ui, tree: &'static [MenuGroup]) {
    let lang = app.lang;
    let pane = super::section::properties_pane(ui.ctx());
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            for group in tree {
                egui::CollapsingHeader::new(theme::header(pick(lang, group.zh, group.en)))
                    .default_open(true)
                    .show(ui, |ui| {
                        for item in group.items {
                            let label = pick(lang, item.zh, item.en);
                            let hint = pick(lang, item.hint_zh, item.hint_en);
                            match item.action {
                                MenuAction::Command(command) => {
                                    let enabled = app.command_is_enabled(command);
                                    let active = item_is_active(item.action, app.module, pane);
                                    if ui
                                        .add_enabled(
                                            enabled,
                                            egui::SelectableLabel::new(active, label),
                                        )
                                        .on_hover_text(hint)
                                        .clicked()
                                    {
                                        app.execute_command(command, ui.ctx());
                                    }
                                }
                                MenuAction::PropertiesPane(target) => {
                                    let active = item_is_active(item.action, app.module, pane);
                                    if ui
                                        .add(egui::SelectableLabel::new(active, label))
                                        .on_hover_text(hint)
                                        .clicked()
                                    {
                                        app.select_module(WorkModule::Properties);
                                        super::section::set_properties_pane(ui.ctx(), target);
                                    }
                                }
                                MenuAction::Table(kind) => {
                                    if ui
                                        .add(egui::Button::new(label))
                                        .on_hover_text(hint)
                                        .clicked()
                                    {
                                        super::table_window::open_table(ui.ctx(), kind);
                                    }
                                }
                                MenuAction::None => {
                                    let placeholder = t(lang, "tree.hint.disabled");
                                    ui.add_enabled(false, egui::Button::new(label))
                                        .on_disabled_hover_text(format!("{hint} - {placeholder}"));
                                }
                            }
                        }
                    });
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use viewport_poc::persistence;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::path::PathBuf::from("unused-settings.json"),
            None,
        )
    }

    /// Every tab has a distinct, non-empty label in both languages, and the
    /// labels are kept short so all four fit on one strip in the narrow panel
    /// (a length proxy for width, since the headless harness has no CJK font).
    #[test]
    fn tree_tab_labels_are_localized_and_compact() {
        for tab in TreeTab::ALL {
            let en = tab.label(Lang::En);
            let zh = tab.label(Lang::Zh);
            assert!(!en.is_empty() && !zh.is_empty(), "{tab:?} label missing");
            assert_ne!(en, zh, "{tab:?} should be localised");
            assert!(
                en.chars().count() <= 8,
                "{tab:?} English label {en:?} is too long for the tab strip"
            );
            assert!(
                zh.chars().count() <= 3,
                "{tab:?} Chinese label {zh:?} is too long for the tab strip"
            );
        }
    }

    /// The index round-trips, and an unset / out-of-range value falls back.
    #[test]
    fn tree_tab_index_round_trips_and_tolerates_bad_values() {
        for tab in TreeTab::ALL {
            assert_eq!(TreeTab::from_index(Some(tab.index())), tab);
        }
        assert_eq!(TreeTab::from_index(None), TreeTab::Menu);
        assert_eq!(TreeTab::from_index(Some(9)), TreeTab::Menu);
    }

    /// The Menu Tree offers the real workflow commands and keeps honest
    /// placeholders for the pieces that are not implemented yet; every item is
    /// labelled and hinted in both languages.
    #[test]
    fn menu_tree_offers_real_commands_and_placeholders() {
        let mut commands = Vec::new();
        let mut placeholders = 0;
        let mut panes = Vec::new();
        for group in MENU_TREE {
            assert!(!group.zh.is_empty() && !group.en.is_empty());
            for item in group.items {
                match item.action {
                    MenuAction::Command(c) => commands.push(c),
                    MenuAction::Table(_) => {}
                    MenuAction::PropertiesPane(p) => panes.push(p),
                    MenuAction::None => placeholders += 1,
                }
                assert!(
                    !item.zh.is_empty() && !item.en.is_empty(),
                    "item {item:?} is missing a label"
                );
                assert!(
                    !item.hint_zh.is_empty() && !item.hint_en.is_empty(),
                    "item {} is missing a hint",
                    item.en
                );
            }
        }
        for expected in [
            Command::AddSupport,
            Command::AddNodeLoad,
            Command::AddMemberLoad,
            Command::RunAnalysis,
            Command::ShowCalculator,
        ] {
            assert!(
                commands.contains(&expected),
                "Menu Tree must offer {expected:?}"
            );
        }
        // The Structure group opens both Properties panes, so 材料特性 and
        // 截面特性 lead to genuinely different inspector content.
        assert!(panes.contains(&PropertiesPane::Material));
        assert!(panes.contains(&PropertiesPane::Section));
        assert!(
            placeholders > 0,
            "the Menu Tree should still carry honest placeholders"
        );
    }

    /// The Menu Tree highlights the leaf that drives the active module / pane,
    /// so the left workflow and the right inspector stay visibly in sync.
    #[test]
    fn menu_tree_active_item_tracks_the_module() {
        // The Geometry → Nodes / Elements leaf switches to the Model module.
        let nodes = MENU_TREE
            .iter()
            .find(|g| g.en == "Geometry")
            .and_then(|g| g.items.first())
            .expect("Geometry group with a Nodes / Elements leaf");
        assert!(
            item_is_active(nodes.action, WorkModule::Model, PropertiesPane::Section),
            "the Geometry leaf must read as active in the Model module"
        );
        assert!(
            !item_is_active(nodes.action, WorkModule::Load, PropertiesPane::Section),
            "the Geometry leaf must not read as active in another module"
        );
        // A non-module command (e.g. Run Analysis) is never a module highlight.
        assert!(!item_is_active(
            MenuAction::Command(Command::RunAnalysis),
            WorkModule::Model,
            PropertiesPane::Section,
        ));
        // The two Properties panes only highlight in the Properties module, and
        // only the pane that is actually active.
        assert!(item_is_active(
            MenuAction::PropertiesPane(PropertiesPane::Material),
            WorkModule::Properties,
            PropertiesPane::Material,
        ));
        assert!(!item_is_active(
            MenuAction::PropertiesPane(PropertiesPane::Material),
            WorkModule::Properties,
            PropertiesPane::Section,
        ));
        assert!(!item_is_active(
            MenuAction::PropertiesPane(PropertiesPane::Section),
            WorkModule::Model,
            PropertiesPane::Section,
        ));
    }

    /// The Tables Tree opens real Task Pane tables; the Group Tree is still an
    /// honest placeholder.
    #[test]
    fn tables_and_group_trees_are_populated() {
        let table_actions = TABLES_TREE
            .iter()
            .flat_map(|g| g.items.iter())
            .filter(|i| matches!(i.action, MenuAction::Table(_)))
            .count();
        assert!(table_actions > 0, "Tables Tree must offer a real table");

        let group_placeholders = GROUP_TREE
            .iter()
            .flat_map(|g| g.items.iter())
            .filter(|i| matches!(i.action, MenuAction::None))
            .count();
        assert!(
            group_placeholders > 0,
            "Group Tree is an honest placeholder for now"
        );
    }

    /// Switching tabs is view state only: the active module is untouched.
    #[test]
    fn switching_tab_is_view_state_only() {
        let mut app = app();
        let before = app.module;
        for tab in TreeTab::ALL {
            app.set_left_tree_tab(tab);
            assert_eq!(app.left_tree_tab, tab);
            assert_eq!(app.module, before, "switching tabs must not change module");
        }
    }

    /// Drawing every tab headlessly must not panic.
    #[test]
    fn tree_menu_draws_headlessly() {
        let mut app = app();
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::pos2(0.0, 0.0),
                egui::vec2(1000.0, 700.0),
            )),
            ..Default::default()
        };
        for tab in TreeTab::ALL {
            app.set_left_tree_tab(tab);
            let _ = ctx.run(input.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    show_tree_menu(&mut app, ui);
                });
            });
        }
    }
}
