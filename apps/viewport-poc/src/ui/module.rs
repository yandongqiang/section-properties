//! MIDAS Gen style work modules.
//!
//! A [`WorkModule`] is the coarse-grained task the user is currently
//! performing.  The active module selects the centre-workpace body and the
//! inspector's sections.  Modules are *not* documents — there is still
//! exactly one model.
//!
//! The strip order matches MIDAS Gen's taskbar:
//!
//! ```text
//! 文件  视图  模型  特性  边界  荷载  分析  结果  设计  表格  工具
//! File View Model Prop  Bdry  Load  Anal  Reslt Dsgn  Table Tool
//! ```
//!
//! * **Model** — nodes and elements (geometry).
//! * **Properties (特性)** — materials and cross-sections.
//! * **Boundary (边界)** — supports and restraints.
//! * **Table (表格)** — result tables (moved here from the bottom dock).
//! * **Tools (工具)** — the section-property calculator and utilities.
//!
//! The modules are switched from the top bar's module buttons, the command
//! palette and the workspace commands.

use viewport_poc::i18n;

/// The active work module.
///
/// `File` and `View` are retained as **routing** variants: the inspector still
/// renders a body for them (and `ui::menu` matches them), but no current menu
/// entry constructs them — the File / View *menus* own those actions now.
/// They are kept rather than deleted so the exhaustive inspector/menu routes
/// keep compiling; `ALL` is consumed by the module-switch tests in
/// `ui::workspace`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WorkModule {
    /// Project / file operations (new, open, save, export).
    #[allow(dead_code)]
    File,
    /// View controls: camera, renderer, panels, theme.
    #[allow(dead_code)]
    View,
    /// Nodes and elements (geometry modelling).
    #[default]
    Model,
    /// Materials and cross-sections.
    Properties,
    /// Supports and boundary conditions.
    Boundary,
    /// Loads, load cases and combinations.
    Load,
    /// Solve and solver options.
    Analysis,
    /// Result display (deformed shape, contour, diagrams).
    Results,
    /// Steel member code checks (AISC 360 LRFD / GB 50017).
    Design,
    /// Numeric result tables.
    Table,
    /// Section property calculator and other utilities.
    Tools,
}

impl WorkModule {
    /// All modules in taskbar order.
    ///
    /// Kept for the headless module-switch tests (`ui::workspace`); the live
    /// strip is `ui::menu::MENU_LAYOUT`.
    #[allow(dead_code)]
    pub const ALL: [WorkModule; 11] = [
        WorkModule::File,
        WorkModule::View,
        WorkModule::Model,
        WorkModule::Properties,
        WorkModule::Boundary,
        WorkModule::Load,
        WorkModule::Analysis,
        WorkModule::Results,
        WorkModule::Design,
        WorkModule::Table,
        WorkModule::Tools,
    ];

    /// Chinese label (the primary UI language).
    pub const fn label_zh(self) -> &'static str {
        match self {
            WorkModule::File => "文件",
            WorkModule::View => "视图",
            WorkModule::Model => "模型",
            WorkModule::Properties => "特性",
            WorkModule::Boundary => "边界",
            WorkModule::Load => "荷载",
            WorkModule::Analysis => "分析",
            WorkModule::Results => "结果",
            WorkModule::Design => "设计",
            WorkModule::Table => "表格",
            WorkModule::Tools => "工具",
        }
    }

    /// English label.
    pub const fn label(self) -> &'static str {
        match self {
            WorkModule::File => "File",
            WorkModule::View => "View",
            WorkModule::Model => "Model",
            WorkModule::Properties => "Properties",
            WorkModule::Boundary => "Boundary",
            WorkModule::Load => "Load",
            WorkModule::Analysis => "Analysis",
            WorkModule::Results => "Results",
            WorkModule::Design => "Design",
            WorkModule::Table => "Table",
            WorkModule::Tools => "Tools",
        }
    }

    /// Localized label for the active UI language.
    pub fn localized(self, lang: i18n::Lang) -> &'static str {
        match lang {
            i18n::Lang::Zh => self.label_zh(),
            i18n::Lang::En => self.label(),
        }
    }

    /// Stable identifier written to the project's `app.module` payload.
    ///
    /// These names are deliberately **independent of the UI language** (they
    /// happen to match the English labels): the file must stay readable after
    /// the user switches to Chinese, and a name written today must keep
    /// loading tomorrow.  Do not rename a variant's name without a migration.
    pub const fn as_name(self) -> &'static str {
        match self {
            WorkModule::File => "File",
            WorkModule::View => "View",
            WorkModule::Model => "Model",
            WorkModule::Properties => "Properties",
            WorkModule::Boundary => "Boundary",
            WorkModule::Load => "Load",
            WorkModule::Analysis => "Analysis",
            WorkModule::Results => "Results",
            WorkModule::Design => "Design",
            WorkModule::Table => "Table",
            WorkModule::Tools => "Tools",
        }
    }

    /// Decode a name written by [`as_name`](Self::as_name).
    ///
    /// Returns `None` for an unknown name (a newer build, a hand-edited file
    /// or a typo).  Callers must warn and keep their current module rather
    /// than failing the project load.
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "File" => Some(WorkModule::File),
            "View" => Some(WorkModule::View),
            "Model" => Some(WorkModule::Model),
            "Properties" => Some(WorkModule::Properties),
            "Boundary" => Some(WorkModule::Boundary),
            "Load" => Some(WorkModule::Load),
            "Analysis" => Some(WorkModule::Analysis),
            "Results" => Some(WorkModule::Results),
            "Design" => Some(WorkModule::Design),
            "Table" => Some(WorkModule::Table),
            "Tools" => Some(WorkModule::Tools),
            _ => None,
        }
    }

    /// One-line description of the module's job (used as a tooltip and as
    /// the placeholder body for the not-yet-implemented modules).
    pub fn describe(self, lang: i18n::Lang) -> &'static str {
        match (self, lang) {
            (WorkModule::File, i18n::Lang::Zh) => "工程文件：新建、打开、保存、导出",
            (WorkModule::View, i18n::Lang::Zh) => "视图：相机、渲染器、面板与主题",
            (WorkModule::Model, i18n::Lang::Zh) => "模型：节点与单元(构件)建模与编辑",
            (WorkModule::Properties, i18n::Lang::Zh) => "特性：材料与截面定义(含国标库)",
            (WorkModule::Boundary, i18n::Lang::Zh) => "边界：支座与约束条件",
            (WorkModule::Load, i18n::Lang::Zh) => "荷载：荷载工况、节点与构件荷载、组合",
            (WorkModule::Analysis, i18n::Lang::Zh) => "分析：运行求解与求解器选项",
            (WorkModule::Results, i18n::Lang::Zh) => "结果：变形、内力与反力显示",
            (WorkModule::Design, i18n::Lang::Zh) => "设计：钢构件规范验算(AISC/GB)",
            (WorkModule::Table, i18n::Lang::Zh) => "表格：节点与构件数值结果",
            (WorkModule::Tools, i18n::Lang::Zh) => "工具：截面特性计算器等",
            (_, _) => "",
        }
    }

    /// English description.
    pub const fn describe_en(self) -> &'static str {
        match self {
            WorkModule::File => "Project files: new, open, save, export",
            WorkModule::View => "View: camera, renderer, panels and theme",
            WorkModule::Model => "Nodes and elements (geometry)",
            WorkModule::Properties => "Materials and cross-sections (GB libraries)",
            WorkModule::Boundary => "Supports and restraint conditions",
            WorkModule::Load => "Load cases, nodal/member loads, combinations",
            WorkModule::Analysis => "Run the solve and solver options",
            WorkModule::Results => "Deformed shape, internal forces, reactions",
            WorkModule::Design => "Steel member code checks (AISC 360 / GB 50017)",
            WorkModule::Table => "Numeric result tables",
            WorkModule::Tools => "Section property calculator and utilities",
        }
    }

    /// Localized description.
    pub fn describe_local(self, lang: i18n::Lang) -> &'static str {
        match lang {
            i18n::Lang::Zh => {
                let d = self.describe(lang);
                if d.is_empty() { self.describe_en() } else { d }
            }
            i18n::Lang::En => self.describe_en(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eleven_modules_in_midas_order() {
        assert_eq!(WorkModule::ALL.len(), 11);
        assert_eq!(WorkModule::ALL[0], WorkModule::File);
        assert_eq!(WorkModule::ALL[1], WorkModule::View);
        assert_eq!(WorkModule::ALL[2], WorkModule::Model);
        assert_eq!(WorkModule::ALL[3], WorkModule::Properties);
        assert_eq!(WorkModule::ALL[4], WorkModule::Boundary);
        assert_eq!(WorkModule::ALL[5], WorkModule::Load);
        assert_eq!(WorkModule::ALL[6], WorkModule::Analysis);
        assert_eq!(WorkModule::ALL[7], WorkModule::Results);
        assert_eq!(WorkModule::ALL[8], WorkModule::Design);
        assert_eq!(WorkModule::ALL[9], WorkModule::Table);
        assert_eq!(WorkModule::ALL[10], WorkModule::Tools);
    }

    #[test]
    fn labels_are_non_empty_in_both_languages() {
        for module in WorkModule::ALL {
            assert!(!module.label().is_empty(), "{module:?}");
            assert!(!module.label_zh().is_empty(), "{module:?}");
            assert!(!module.describe_en().is_empty(), "{module:?}");
            assert!(!module.describe(i18n::Lang::Zh).is_empty(), "{module:?}");
            assert_eq!(module.localized(i18n::Lang::Zh), module.label_zh());
        }
    }

    #[test]
    fn default_module_is_model() {
        assert_eq!(WorkModule::default(), WorkModule::Model);
    }

    /// Every module must survive the on-disk name round-trip, and the names
    /// must be unique so a file can never decode to the wrong module.
    #[test]
    fn module_names_round_trip_and_are_unique() {
        let mut seen = std::collections::HashSet::new();
        for module in WorkModule::ALL {
            let name = module.as_name();
            assert!(!name.is_empty(), "{module:?}");
            assert!(seen.insert(name), "duplicate on-disk name {name:?}");
            assert_eq!(
                WorkModule::from_name(name),
                Some(module),
                "{name:?} must decode back to {module:?}"
            );
        }
        assert_eq!(seen.len(), WorkModule::ALL.len());
    }

    /// An unknown / newer name must be rejected (the caller warns and keeps
    /// the current module) rather than silently falling back to a valid one.
    #[test]
    fn unknown_module_name_returns_none() {
        assert_eq!(WorkModule::from_name("Bogus"), None);
        assert_eq!(WorkModule::from_name(""), None);
        assert_eq!(
            WorkModule::from_name("model"),
            None,
            "names are exact and case-sensitive"
        );
    }
}
