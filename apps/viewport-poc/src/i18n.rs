//! UI language and CJK font loading.
//!
//! The app ships a **Chinese / English** switch.  Two pieces make it work:
//!
//! 1. [`install_fonts`] — egui's built-in fonts contain only Latin glyphs, so
//!    every Chinese string renders as a tofu square (□) until a CJK font is
//!    registered as a fallback.  We look up a system font that actually covers
//!    CJK (in the platform's usual places) and add it; if none is found the
//!    app keeps working in English and says so once.
//! 2. [`Lang`] + [`t`] — the translation table used by the chrome.
//!
//! Translation is deliberately scoped to the **chrome** (menus, modules,
//! dialogs, status line, panel headers): the deep technical field labels of the
//! inspector stay in their engineering units and vocabulary in both languages.

use egui;

/// The UI language.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Lang {
    /// English (the historical default).
    #[default]
    En,
    /// 简体中文.
    Zh,
}

impl Lang {
    /// Both languages, in menu order.
    pub const ALL: [Lang; 2] = [Lang::En, Lang::Zh];

    /// Label for the language menu.
    pub const fn label(self) -> &'static str {
        match self {
            Lang::En => "English",
            Lang::Zh => "中文",
        }
    }

    /// Persisted key (settings file).
    pub const fn key(self) -> &'static str {
        match self {
            Lang::En => "En",
            Lang::Zh => "Zh",
        }
    }

    /// Parse a persisted key (unknown → the default).
    pub fn from_key(key: &str) -> Option<Lang> {
        match key {
            "En" => Some(Lang::En),
            "Zh" => Some(Lang::Zh),
            _ => None,
        }
    }
}

/// Translate a key into the active language, falling back to English and then
/// to the key itself.
///
/// Keys are stable identifiers (`menu.file`, `dlg.units.title`, …) so the
/// table can be reviewed without reading the call sites.
pub fn t(lang: Lang, key: &str) -> &'static str {
    let table: &[(&str, &str, &str)] = &[
        // (key, english, chinese)
        ("menu.file", "File", "文件"),
        ("menu.edit", "Edit", "编辑"),
        ("menu.view", "View", "视图"),
        ("menu.boundary", "Boundary", "边界"),
        ("menu.analysis", "Analysis", "分析"),
        ("menu.results", "Results", "结果"),
        ("menu.help", "Help", "帮助"),
        ("module.model", "Model", "模型"),
        ("module.properties", "Properties", "特性"),
        ("module.boundary", "Boundary", "边界"),
        ("module.design", "Design", "设计"),
        ("module.table", "Table", "表格"),
        ("module.tools", "Tools", "工具"),
        ("module.section", "Section", "截面"),
        (
            "tools.calculator",
            "Section property calculator",
            "截面特性计算器",
        ),
        (
            "tools.open_calculator",
            "Open custom section calculator\u{2026}",
            "打开自定义截面计算器\u{2026}",
        ),
        (
            "tools.open_calculator.hint",
            "Open the node / DXF custom-section calculator window",
            "打开节点 / DXF 自定义截面计算器窗口",
        ),
        ("tools.shape", "Shape", "形状"),
        ("tools.dims_mm", "Dimensions (mm)", "尺寸 (mm)"),
        ("tools.density", "Density (kg/m³)", "密度 (kg/m³)"),
        ("tools.results", "Geometric properties", "几何特性"),
        // ── Custom-section calculator window ──────────────────────────────
        (
            "calc.title",
            "Custom section property calculator",
            "自定义截面特性计算器",
        ),
        (
            "calc.subtitle",
            "Nodes in mm \u{00b7} outer contour + holes \u{00b7} DXF import \u{00b7} mesh \u{00b7} torsion J",
            "节点以毫米计 \u{00b7} 外轮廓+孔洞 \u{00b7} DXF 导入 \u{00b7} 网格 \u{00b7} 扭转常数 J",
        ),
        ("calc.outer", "Outer contour (mm)", "外轮廓 (毫米)"),
        ("calc.holes", "Holes", "孔洞"),
        ("calc.hole", "Hole", "孔"),
        (
            "calc.no_holes",
            "No holes \u{2014} the solid outer contour only.",
            "无孔洞 \u{2014}\u{2014} 仅实心外轮廓。",
        ),
        ("calc.add_point", "Add point", "添加点"),
        ("calc.add_hole", "Add hole", "添加孔"),
        ("calc.reset_rect", "Reset to rectangle", "重置为矩形"),
        ("calc.up", "Move up", "上移"),
        ("calc.down", "Move down", "下移"),
        (
            "calc.insert",
            "Insert a point after this row",
            "在此行后插入点",
        ),
        ("calc.remove", "Remove this row", "删除此行"),
        ("calc.dxf", "DXF import", "DXF 导入"),
        (
            "calc.dxf_hint",
            "Read a .dxf drawing's closed contours and unit into the node tables.",
            "将 .dxf 图纸的闭合轮廓及其单位读入节点表。",
        ),
        ("calc.dxf_path", "DXF file path", "DXF 文件路径"),
        ("calc.import_unit", "Drawing unit", "图纸单位"),
        ("calc.import", "Import", "导入"),
        (
            "calc.dxf_no_path",
            "Enter a DXF file path first.",
            "请先输入 DXF 文件路径。",
        ),
        ("calc.dxf_imported", "Imported", "已导入"),
        ("calc.dxf_failed", "Import failed", "导入失败"),
        ("calc.unitless", "unitless", "无单位"),
        ("calc.close", "Close", "关闭"),
        ("calc.mesh", "Mesh", "网格"),
        ("calc.mesh_build", "Generate mesh", "生成网格"),
        ("calc.mesh_nodes", "Nodes", "节点数"),
        ("calc.mesh_elements", "Elements", "单元数"),
        ("calc.mesh_holes", "Hole loops", "孔环数"),
        (
            "calc.properties",
            "Geometric properties (live)",
            "几何特性 (实时)",
        ),
        (
            "calc.compute_j",
            "Compute torsion J (slow)",
            "计算扭转常数 J (慢)",
        ),
        (
            "calc.compute_j_running",
            "Computing J\u{2026}",
            "正在计算 J\u{2026}",
        ),
        (
            "calc.compute_j_again",
            "Recompute torsion J (slow)",
            "重新计算扭转常数 J (慢)",
        ),
        (
            "calc.j_warn",
            "The warping FEM can take minutes for a many-node outline; it runs in the background so the window stays responsive.",
            "多节点轮廓的翘曲有限元可能需要数分钟；其在后台运行，窗口保持响应。",
        ),
        ("calc.j_not_computed", "J not computed yet.", "尚未计算 J。"),
        (
            "calc.j_needs_geometry",
            "Fix the contour first \u{2014} there is no valid geometry to solve.",
            "请先修正轮廓 \u{2014}\u{2014} 当前没有可求解的有效几何。",
        ),
        ("calc.apply", "Apply to selected member", "应用到所选构件"),
        (
            "calc.apply_hint",
            "Writes E, G, A, Iy, Iz, J into the selected member's section (one undo step).",
            "将 E、G、A、Iy、Iz、J 写入所选构件的截面 (单步撤销)。",
        ),
        (
            "calc.no_member",
            "Select a member in the viewport or model tree first.",
            "请先在视口或模型树中选择一个构件。",
        ),
        (
            "calc.need_j",
            "Compute torsion J first \u{2014} the member needs a positive J.",
            "请先计算扭转常数 J \u{2014}\u{2014} 构件需要正的 J。",
        ),
        // ── DXF length-unit choices (import picker) ───────────────────────
        ("dxf.unit.mm", "Millimetres (mm)", "毫米 (mm)"),
        ("dxf.unit.cm", "Centimetres (cm)", "厘米 (cm)"),
        ("dxf.unit.m", "Metres (m)", "米 (m)"),
        ("dxf.unit.in", "Inches (in)", "英寸 (in)"),
        ("dxf.unit.ft", "Feet (ft)", "英尺 (ft)"),
        (
            "dxf.unit.detect_mm",
            "From $INSUNITS (assume mm if unitless)",
            "按 $INSUNITS (无单位时按毫米)",
        ),
        (
            "dxf.unit.detect_m",
            "From $INSUNITS (assume m if unitless)",
            "按 $INSUNITS (无单位时按米)",
        ),
        ("props.add_material", "Add material", "添加材料"),
        ("props.add_section", "Add section", "添加截面"),
        // ── Properties (特性) dropdown + dialogs ──────────────────────────
        (
            "props.add_material_property",
            "Add material property\u{2026}",
            "添加材料特性",
        ),
        (
            "props.add_section_property",
            "Add section property\u{2026}",
            "添加截面特性",
        ),
        (
            "props.add_material_hint",
            "Define a new material (E, \u{03bd}, \u{03c1}) and assign it to a member",
            "定义新材料 (E、\u{03bd}、\u{03c1}) 并赋给构件",
        ),
        (
            "props.add_section_hint",
            "Add a section property from the profile database or the custom calculator",
            "从截面库或自定义计算器添加截面特性",
        ),
        ("props.panel", "Properties panel", "特性面板"),
        (
            "props.panel_hint",
            "Open the Properties module (materials, sections, profile database)",
            "打开特性模块 (材料、截面、截面库)",
        ),
        ("props.close", "Close", "关闭"),
        (
            "props.material.title",
            "Add material property",
            "添加材料特性",
        ),
        (
            "props.material.hint",
            "Define a material and assign it to the selected member. E and G go into the member's section; \u{03c1} sets its self-weight.",
            "定义材料并赋给所选构件。E、G 写入构件截面；\u{03c1} 决定其自重。",
        ),
        ("props.material.name", "Name", "名称"),
        (
            "props.material.e",
            "Young's modulus E (Pa)",
            "弹性模量 E (Pa)",
        ),
        (
            "props.material.nu",
            "Poisson's ratio \u{03bd}",
            "泊松比 \u{03bd}",
        ),
        (
            "props.material.g",
            "Shear modulus G (Pa)",
            "剪切模量 G (Pa)",
        ),
        (
            "props.material.custom_g",
            "Specify G explicitly",
            "自定义 G",
        ),
        (
            "props.material.density",
            "Density \u{03c1} (kg/m\u{00b3})",
            "密度 \u{03c1} (kg/m\u{00b3})",
        ),
        ("props.material.add", "Add to library", "添加到库"),
        (
            "props.material.library",
            "Defined materials (this session)",
            "已定义材料 (本次会话)",
        ),
        (
            "props.material.empty",
            "No materials defined yet.",
            "尚未定义材料。",
        ),
        (
            "props.material.assign",
            "Assign to selected member",
            "赋给所选构件",
        ),
        (
            "props.material.no_member",
            "Select a member in the viewport or model tree first.",
            "请先在视口或模型树中选择一个构件。",
        ),
        (
            "props.material.err_name",
            "Enter a material name.",
            "请输入材料名称。",
        ),
        (
            "props.material.err_e",
            "E must be a positive, finite number.",
            "E 必须为有限正数。",
        ),
        (
            "props.material.err_nu",
            "\u{03bd} must be in (-1, 0.5).",
            "\u{03bd} 必须位于 (-1, 0.5)。",
        ),
        (
            "props.material.err_g",
            "G must be a positive, finite number.",
            "G 必须为有限正数。",
        ),
        (
            "props.material.err_density",
            "\u{03c1} must be a positive, finite number.",
            "\u{03c1} 必须为有限正数。",
        ),
        (
            "props.section.title",
            "Add section property",
            "添加截面特性",
        ),
        (
            "props.section.note",
            "Choose how to define the section. The model is unchanged until you bind or apply.",
            "选择截面定义方式。在你绑定或应用之前，模型保持不变。",
        ),
        ("props.section.database", "Database section", "数据库截面"),
        (
            "props.section.database_hint",
            "Browse the profile catalogue and bind a profile to the selected member.",
            "浏览截面库并将截面绑定到所选构件。",
        ),
        (
            "props.section.open_db",
            "Open profile database",
            "打开截面库",
        ),
        (
            "props.section.custom",
            "Custom numeric section",
            "自定义数值截面",
        ),
        (
            "props.section.custom_hint",
            "Draw an outline (or import a DXF), mesh it and read E, G, A, Iy, Iz, J.",
            "绘制轮廓 (或导入 DXF)，划分网格并读取 E、G、A、Iy、Iz、J。",
        ),
        (
            "props.section.open_calc",
            "Open custom calculator",
            "打开自定义计算器",
        ),
        ("module.load", "Load", "荷载"),
        ("module.analysis", "Analysis", "分析"),
        ("module.results", "Results", "结果"),
        ("module.active", " (active)", " (当前)"),
        ("btn.ok", "OK", "确定"),
        ("btn.cancel", "Cancel", "取消"),
        ("btn.apply", "Apply", "适用"),
        ("btn.save", "Save", "保存"),
        ("btn.open", "Open…", "打开…"),
        ("btn.save_as", "Save As…", "另存为…"),
        ("btn.save_img", "Viewport screenshot…", "视口截图…"),
        ("btn.dont_save", "Don't Save", "不保存"),
        ("btn.language", "Language", "语言"),
        ("dlg.unsaved.title", "Unsaved Changes", "未保存的更改"),
        (
            "dlg.unsaved.body",
            "You have unsaved changes.",
            "当前有未保存的更改。",
        ),
        (
            "dlg.unsaved.question",
            "Save before proceeding?",
            "是否保存后继续？",
        ),
        (
            "dlg.unsaved.no_path",
            "No file path. Enter a path or cancel.",
            "没有文件路径。请输入路径或取消。",
        ),
        ("dlg.units.title", "Unit System", "单位体系"),
        ("dlg.units.length", "Length", "长度"),
        ("dlg.units.force", "Force (Mass)", "力 (质量)"),
        ("dlg.units.heat", "Heat", "热度"),
        ("dlg.units.temperature", "Temperature", "温度"),
        (
            "dlg.units.notice",
            "Note: the chosen units are shown in the corresponding dialogs. Values and units cannot be changed.",
            "注意：选择的单位将显示到相对应对话框中。数值和单位不能更改。",
        ),
        (
            "dlg.units.set_default",
            "Set as default unit system",
            "设定为默认单位体系",
        ),
        ("panel.project", "Project", "工程"),
        ("panel.explorer", "Model Explorer", "模型浏览"),
        ("panel.output", "Output dock (Ctrl+M)", "输出窗格 (Ctrl+M)"),
        ("panel.right", "Right panel (Ctrl+I)", "右侧面板 (Ctrl+I)"),
        ("panel.hide", "Hide", "隐藏"),
        ("tree.tab.menu", "Menu", "菜单"),
        ("tree.tab.tables", "Tables", "表格"),
        ("tree.tab.group", "Group", "组"),
        ("tree.tab.works", "Works", "工作"),
        (
            "tree.hint.disabled",
            "Placeholder - not implemented yet",
            "占位 - 尚未实现",
        ),
        (
            "hint.select_node_first",
            "Select a node or member first to use these tools.",
            "请先选择节点或构件，再使用这些工具。",
        ),
        ("table.title", "Table Window", "表格窗口"),
        ("table.section", "Table", "表格"),
        ("table.close", "Close", "关闭"),
        ("table.no_model", "No model loaded", "未加载模型"),
        (
            "table.edit_hint",
            "Edit a cell to move the node - committed to undo history on release.",
            "编辑单元格可移动节点 - 松开后写入撤销历史。",
        ),
        (
            "table.no_result",
            "No current result - solve first",
            "无当前结果 - 请先运行分析",
        ),
        ("table.nodes", "Nodes", "节点"),
        ("table.elements", "Elements", "单元"),
        ("table.supports", "Supports", "支承"),
        ("table.loads", "Loads", "荷载"),
        ("table.displacements", "Displacements", "位移"),
        ("table.reactions", "Reactions", "反力"),
        ("table.member_forces", "Member Forces", "构件内力"),
        ("table.connectors", "Connectors", "连接单元"),
        (
            "table.no_connectors",
            "No connectors defined \u{2014} add an elastic link from the Boundary menu.",
            "未定义连接单元 \u{2014} 请从 边界 菜单添加弹性连接。",
        ),
        ("table.steel_design", "Steel Check", "钢构件验算"),
        ("table.concrete_design", "Concrete Check", "混凝土构件验算"),
        ("cmdline.label", "Command", "命令"),
        (
            "cmdline.hint",
            "Type a command, press Enter (Esc clears)",
            "输入命令后回车运行 (Esc 清空)",
        ),
        ("cmdline.unknown", "Unknown command", "未知命令"),
        ("cmdline.executed", "Ran", "已执行"),
        ("tab.problems", "Problems", "问题"),
        ("tab.solver_log", "Solver Log", "求解日志"),
        ("tab.history", "History", "历史"),
        ("tab.results", "Results", "结果"),
        ("tab.design", "Design", "设计"),
        (
            "design.moved",
            "The member design checks are in the Design tab. The utilisation shown there is sampled along the member, not read at its ends.",
            "构件验算在设计选项卡中；那里显示的利用率沿构件全长采样，而不是取自杆端。",
        ),
        ("design.open", "Open Design tab", "打开设计选项卡"),
        ("tab.problems_hint", "Warnings and errors", "警告与错误"),
        (
            "tab.log_hint",
            "Informational messages (analysis / solve output)",
            "提示信息 (分析 / 求解输出)",
        ),
        (
            "tab.history_hint",
            "Edit history (newest first)",
            "编辑历史 (最新在前)",
        ),
        (
            "tab.design_hint",
            "GB 50017 steel member checks of the displayed result",
            "当前显示结果的 GB 50017 钢构件验算",
        ),
        (
            "tab.results_hint",
            "Numeric result tables for the displayed result",
            "当前显示结果的数值表格",
        ),
        ("tab.problems_clear", "Clear", "清除"),
        (
            "tab.clear_hint",
            "Clear warning / error messages",
            "清除警告 / 错误信息",
        ),
        ("status.no_model", "No model loaded", "未加载模型"),
        ("status.nodes", "Nodes", "节点"),
        ("status.members", "Members", "构件"),
        ("status.analysis_ok", "Analysis: OK", "分析: 完成"),
        ("status.analysis_stale", "Analysis: STALE", "分析: 过期"),
        ("status.analysis_failed", "Analysis: FAILED", "分析: 失败"),
        (
            "status.analysis_not_run",
            "Analysis: not run",
            "分析: 未运行",
        ),
        ("status.editing", "Editing", "编辑中"),
        ("status.result", "Result", "结果"),
        ("status.sw", "(SW)", "(自重)"),
        (
            "status.unit_system",
            "Unit system (right-click for quick switch)",
            "单位体系 (右键快速切换)",
        ),
        ("help.mouse", "Mouse", "鼠标"),
        ("help.keyboard", "Keyboard", "键盘"),
        ("help.select", "Left click: select", "左键单击: 选择"),
        ("help.box_select", "Left drag: box select", "左键拖动: 框选"),
        (
            "help.toggle",
            "Shift+click: toggle in selection",
            "Shift+单击: 切换选择",
        ),
        (
            "help.add",
            "Ctrl+click: add to selection",
            "Ctrl+单击: 添加选择",
        ),
        ("help.pan", "Middle drag: pan", "中键拖动: 平移"),
        (
            "help.orbit",
            "Shift+middle drag: orbit",
            "Shift+中键拖动: 旋转",
        ),
        ("help.rpan", "Right drag: pan", "右键拖动: 平移"),
        ("help.zoom", "Wheel: zoom", "滚轮: 缩放"),
        (
            "help.cut",
            "Alt+left drag: slide section cut",
            "Alt+左键拖动: 移动剖切面",
        ),
        (
            "help.quick_edit",
            "Double-click: quick edit",
            "双击: 快速编辑",
        ),
        (
            "help.ctx_menu",
            "Right-click: context menu",
            "右键: 上下文菜单",
        ),
        ("help.reset", "R: reset view", "R: 重置视图"),
        ("help.fit", "F: fit / zoom extents", "F: 缩放至全部"),
        ("help.views", "1-4: standard views", "1-4: 标准视图"),
        (
            "help.all",
            "Ctrl+A: select all visible",
            "Ctrl+A: 选择全部可见",
        ),
        ("help.del", "Delete: delete selection", "Delete: 删除所选"),
        ("help.esc", "Esc: clear selection", "Esc: 取消选择"),
        (
            "help.undo",
            "Ctrl+Z / Ctrl+Y: undo / redo",
            "Ctrl+Z / Ctrl+Y: 撤销 / 重做",
        ),
        (
            "help.shot",
            "Ctrl+Shift+S: viewport screenshot",
            "Ctrl+Shift+S: 视口截图",
        ),
        (
            "help.palette",
            "Command Palette… (Ctrl+Shift+P)",
            "命令面板… (Ctrl+Shift+P)",
        ),
        (
            "font.missing",
            "No CJK font found — Chinese text will not render. Install a CJK system font and restart.",
            "未找到中文字体 —— 中文将无法显示。请安装中文字体后重启。",
        ),
    ];
    let idx = if lang == Lang::Zh { 1 } else { 0 };
    for (key_name, en, zh) in table {
        if *key_name == key {
            let v = [*en, *zh][idx];
            return if v.is_empty() { en } else { v };
        }
    }
    "??"
}
// ── CJK fonts ─────────────────────────────────────────────────────────

/// A candidate font file: (path, human name).
#[cfg(target_os = "windows")]
fn font_candidates() -> Vec<std::path::PathBuf> {
    let windir = std::env::var("SYSTEMROOT").unwrap_or_else(|_| "C:\\Windows".into());
    let root = std::path::PathBuf::from(windir).join("Fonts");
    [
        "msyh.ttc",   // Microsoft YaHei (Windows 7+)
        "msyh.ttf",   // YaHei (standalone)
        "simhei.ttf", // SimHei
        "simsun.ttc", // SimSun
        "Deng.ttf",   // DengXian
    ]
    .iter()
    .map(|f| root.join(f))
    .collect()
}

/// A candidate font file: (path, human name).
#[cfg(target_os = "macos")]
fn font_candidates() -> Vec<std::path::PathBuf> {
    [
        "/System/Library/Fonts/Supplemental/Songti.ttc",
        "/System/Library/Fonts/PingFang.ttc",
        "/System/Library/Fonts/STHeiti Light.ttc",
        "/Library/Fonts/Arial Unicode.ttf",
    ]
    .iter()
    .map(std::path::PathBuf::from)
    .collect()
}

/// A candidate font file: (path, human name).
#[cfg(not(any(target_os = "windows", target_os = "macos")))]
fn font_candidates() -> Vec<std::path::PathBuf> {
    [
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    .iter()
    .map(std::path::PathBuf::from)
    .collect()
}

/// Register a CJK-capable font as egui's fallback.
///
/// egui's default font set is Latin-only, so every CJK glyph renders as a tofu
/// square (□).  We take the first system font we can load and append it to the
/// proportional **and** monospace families as a fallback, which is all egui
/// needs to render Chinese (the Latin glyphs still come from the built-in
/// fonts first).
///
/// Returns the font file that was used, or `None` when nothing could be
/// loaded — the app keeps working, and the caller reports the missing font.
pub fn install_fonts(ctx: &egui::Context) -> Option<String> {
    let mut fonts = egui::FontDefinitions::default();
    for path in font_candidates() {
        let Ok(bytes) = std::fs::read(&path) else {
            continue;
        };
        // Reject anything that clearly isn't a font (ttc/ttf/otf headers).
        let magic = bytes.first().copied().unwrap_or(0);
        let looks_ttf = bytes.starts_with(b"\x00\x01\x00\x00") || bytes.starts_with(b"OTTO");
        let looks_ttc = bytes.starts_with(b"ttcf");
        if !(looks_ttf || looks_ttc) || magic == 0 {
            continue;
        }
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .unwrap_or_else(|| "font".into());
        fonts
            .font_data
            .insert(name.clone(), egui::FontData::from_owned(bytes));
        // Fall back on it for every family so Chinese renders everywhere.
        for family in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] {
            fonts.families.entry(family).or_default().push(name.clone());
        }
        ctx.set_fonts(fonts);
        return Some(name);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn english_is_the_default() {
        assert_eq!(Lang::default(), Lang::En);
        assert_eq!(Lang::ALL.len(), 2);
    }

    #[test]
    fn keys_round_trip() {
        for lang in Lang::ALL {
            assert_eq!(Lang::from_key(lang.key()), Some(lang));
        }
        assert_eq!(Lang::from_key("Klingon"), None);
    }

    #[test]
    fn both_languages_translate_the_chrome() {
        for key in [
            "menu.file",
            "menu.edit",
            "menu.view",
            "menu.boundary",
            "menu.analysis",
            "menu.results",
            "menu.help",
            "module.model",
            "module.section",
            "module.load",
            "module.results",
            "tools.calculator",
            "tools.open_calculator",
            "tools.open_calculator.hint",
            "tools.shape",
            "tools.dims_mm",
            "tools.density",
            "tools.results",
            "calc.title",
            "calc.subtitle",
            "calc.outer",
            "calc.holes",
            "calc.hole",
            "calc.no_holes",
            "calc.add_point",
            "calc.add_hole",
            "calc.reset_rect",
            "calc.up",
            "calc.down",
            "calc.insert",
            "calc.remove",
            "calc.dxf",
            "calc.dxf_hint",
            "calc.dxf_path",
            "calc.import_unit",
            "calc.import",
            "calc.dxf_no_path",
            "calc.dxf_imported",
            "calc.dxf_failed",
            "calc.unitless",
            "calc.close",
            "calc.mesh",
            "calc.mesh_build",
            "calc.mesh_nodes",
            "calc.mesh_elements",
            "calc.mesh_holes",
            "calc.properties",
            "calc.compute_j",
            "calc.compute_j_running",
            "calc.compute_j_again",
            "calc.j_warn",
            "calc.j_not_computed",
            "calc.j_needs_geometry",
            "calc.apply",
            "calc.apply_hint",
            "calc.no_member",
            "calc.need_j",
            "dxf.unit.mm",
            "dxf.unit.cm",
            "dxf.unit.m",
            "dxf.unit.in",
            "dxf.unit.ft",
            "dxf.unit.detect_mm",
            "dxf.unit.detect_m",
            "props.add_material",
            "props.add_section",
            "props.add_material_property",
            "props.add_section_property",
            "props.add_material_hint",
            "props.add_section_hint",
            "props.panel",
            "props.panel_hint",
            "props.close",
            "props.material.title",
            "props.material.hint",
            "props.material.name",
            "props.material.e",
            "props.material.nu",
            "props.material.g",
            "props.material.custom_g",
            "props.material.density",
            "props.material.add",
            "props.material.library",
            "props.material.empty",
            "props.material.assign",
            "props.material.no_member",
            "props.material.err_name",
            "props.material.err_e",
            "props.material.err_nu",
            "props.material.err_g",
            "props.material.err_density",
            "props.section.title",
            "props.section.note",
            "props.section.database",
            "props.section.database_hint",
            "props.section.open_db",
            "props.section.custom",
            "props.section.custom_hint",
            "props.section.open_calc",
            "btn.ok",
            "btn.cancel",
            "btn.apply",
            "btn.save",
            "btn.dont_save",
            "btn.language",
            "dlg.unsaved.title",
            "dlg.unsaved.body",
            "dlg.unsaved.question",
            "dlg.unsaved.no_path",
            "dlg.units.title",
            "dlg.units.length",
            "dlg.units.force",
            "dlg.units.heat",
            "dlg.units.temperature",
            "dlg.units.notice",
            "dlg.units.set_default",
            "panel.project",
            "panel.explorer",
            "panel.hide",
            "tree.tab.menu",
            "tree.tab.tables",
            "tree.tab.group",
            "tree.tab.works",
            "tree.hint.disabled",
            "hint.select_node_first",
            "table.title",
            "table.section",
            "table.close",
            "table.no_model",
            "table.no_result",
            "table.edit_hint",
            "table.nodes",
            "table.elements",
            "table.supports",
            "table.loads",
            "table.displacements",
            "table.reactions",
            "table.member_forces",
            "table.connectors",
            "table.no_connectors",
            "table.steel_design",
            "table.concrete_design",
            "cmdline.label",
            "cmdline.hint",
            "cmdline.unknown",
            "cmdline.executed",
            "tab.problems",
            "tab.solver_log",
            "tab.history",
            "tab.results",
            "tab.design",
            "design.moved",
            "design.open",
            "tab.problems_hint",
            "tab.log_hint",
            "tab.history_hint",
            "tab.results_hint",
            "tab.design_hint",
            "tab.problems_clear",
            "tab.clear_hint",
            "status.no_model",
            "status.nodes",
            "status.members",
            "status.analysis_ok",
            "status.analysis_stale",
            "status.analysis_failed",
            "status.analysis_not_run",
            "status.editing",
            "status.result",
            "status.sw",
            "help.mouse",
            "help.keyboard",
            "help.select",
            "help.palette",
            "font.missing",
        ] {
            let en = t(Lang::En, key);
            let zh = t(Lang::Zh, key);
            assert!(!en.is_empty(), "{key} has no English text");
            assert!(!zh.is_empty(), "{key} has no Chinese text");
            assert_ne!(en, zh, "{key} should differ between languages");
            assert_ne!(zh, "??", "{key} is untranslated");
        }
    }

    #[test]
    fn unknown_keys_report_a_visible_marker() {
        assert_eq!(t(Lang::En, "nope.missing"), "??");
        assert_eq!(t(Lang::Zh, "nope.missing"), "??");
    }

    #[test]
    fn cjk_is_translated_where_it_matters() {
        assert_eq!(t(Lang::Zh, "dlg.units.title"), "单位体系");
        assert_eq!(t(Lang::En, "dlg.units.title"), "Unit System");
        assert_eq!(t(Lang::Zh, "status.sw"), "(自重)");
        assert_eq!(t(Lang::Zh, "tab.results"), "结果");
    }
}
