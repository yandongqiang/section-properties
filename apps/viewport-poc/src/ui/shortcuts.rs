//! Shortcut binding table (GUI round G3, item ⑦): the single registry
//! of keyboard / mouse bindings that used to be scattered across
//! `actions::handle_shortcuts`, `viewport.rs`, snapview, results_view,
//! the palette and the hand-written viewport help line.
//!
//! The table is descriptive (the handlers stay where they are), but it
//! is now the source for:
//! * the viewport bottom help line (EN + ZH, generated — no longer a
//!   hand-written constant that drifts from the handlers);
//! * a conflict test (same keys twice in one scope);
//! * a cross-check against `Command::shortcut()` metadata;
//! * a consistency test against manual chapter 9 (`docs/09-快捷键.md`),
//!   which must list every binding's keys.
//!
//! Scopes keep context-dependent keys apart: Enter confirms a dialog
//! footer primary button, executes the palette row, and closes a
//! polygon — three scopes, no conflict.  Enter-confirm (G3 closure of
//! the G2 footer decision) fires only from the footer primary button
//! with no text-edit focus; see `theme::footer_button`.

/// Where a binding applies.
#[allow(dead_code)] // read by the registry tests
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Scope {
    /// Whole window (no text-edit focus).
    Global,
    /// Viewport canvas.
    Viewport,
    /// Polygon selection in progress.
    Polygon,
    /// Command palette open.
    Palette,
    /// Dialog with a footer (primary button).
    Dialog,
    /// Construction-stage slider over the viewport.
    Stage,
    /// Direct modeling in progress (MODELING M1).
    Modeling,
}

/// One binding.
#[allow(dead_code)] // scope/command_id read by the registry tests
#[derive(Debug, Clone, Copy)]
pub struct Binding {
    /// Key / gesture display, e.g. `"Shift+F"`, `"L-drag"`.
    pub keys: &'static str,
    pub scope: Scope,
    /// Action, English.
    pub action_en: &'static str,
    /// Action, Simplified Chinese.
    pub action_zh: &'static str,
    /// `Command::id()` when this binding runs a registry command
    /// (cross-checked against `Command::shortcut()`).
    pub command_id: Option<&'static str>,
    /// Shown in the generated viewport bottom help line.
    pub in_help: bool,
}

const fn b(
    keys: &'static str,
    scope: Scope,
    action_en: &'static str,
    action_zh: &'static str,
) -> Binding {
    Binding {
        keys,
        scope,
        action_en,
        action_zh,
        command_id: None,
        in_help: false,
    }
}

const fn bc(
    keys: &'static str,
    scope: Scope,
    action_en: &'static str,
    action_zh: &'static str,
    command_id: &'static str,
) -> Binding {
    Binding {
        keys,
        scope,
        action_en,
        action_zh,
        command_id: Some(command_id),
        in_help: false,
    }
}

const fn bh(
    keys: &'static str,
    scope: Scope,
    action_en: &'static str,
    action_zh: &'static str,
) -> Binding {
    Binding {
        keys,
        scope,
        action_en,
        action_zh,
        command_id: None,
        in_help: true,
    }
}

const fn bch(
    keys: &'static str,
    scope: Scope,
    action_en: &'static str,
    action_zh: &'static str,
    command_id: &'static str,
) -> Binding {
    Binding {
        keys,
        scope,
        action_en,
        action_zh,
        command_id: Some(command_id),
        in_help: true,
    }
}

/// Every binding, grouped by scope.  Handlers: global keys in
/// `actions::handle_shortcuts` + `main.rs` (screenshot / palette),
/// viewport gestures in `viewport.rs` (`drag_action` / `click_select`),
/// F9 in snapview, stage arrows in results_view, palette keys in
/// `palette.rs`, dialog Enter/Esc in `theme` footer components.
pub const BINDINGS: &[Binding] = &[
    // ── Global ──
    bc("Ctrl+Z", Scope::Global, "undo", "撤销", "edit.undo"),
    bc("Ctrl+Y", Scope::Global, "redo", "重做", "edit.redo"),
    bc("Ctrl+Shift+Z", Scope::Global, "redo", "重做", "edit.redo"),
    bc(
        "Ctrl+A",
        Scope::Global,
        "select all visible",
        "全选可见",
        "selection.all",
    ),
    bc(
        "Del",
        Scope::Global,
        "delete selection",
        "删除选择",
        "edit.delete",
    ),
    bc(
        "Ctrl+M",
        Scope::Global,
        "toggle bottom dock",
        "开关底部面板",
        "panel.bottom",
    ),
    bc(
        "Ctrl+I",
        Scope::Global,
        "toggle inspector",
        "开关检查器",
        "panel.right",
    ),
    bc(
        "Ctrl+Shift+S",
        Scope::Global,
        "BMP screenshot",
        "BMP 截图",
        "tools.screenshot",
    ),
    bc(
        "Ctrl+Shift+P",
        Scope::Global,
        "command palette",
        "命令面板",
        "tools.palette",
    ),
    bc(
        "M",
        Scope::Global,
        "modeling / selection mode",
        "建模/选择模式切换",
        "modeling.mode",
    ),
    bc(
        "N",
        Scope::Global,
        "draw node",
        "绘制节点",
        "modeling.draw_node",
    ),
    bc(
        "B",
        Scope::Global,
        "draw beam",
        "绘制梁",
        "modeling.draw_beam",
    ),
    bc(
        "P",
        Scope::Global,
        "draw plate",
        "绘制板",
        "modeling.draw_plate",
    ),
    bc(
        "Ctrl+D",
        Scope::Global,
        "linear array",
        "线性阵列",
        "node_element.linear_array",
    ),
    bc(
        "Shift+M",
        Scope::Global,
        "mirror selection",
        "镜像选择集",
        "node_element.mirror_selection",
    ),
    bc(
        "F9",
        Scope::Global,
        "toggle snap",
        "开关捕捉",
        "snap.toggle",
    ),
    // ── Viewport gestures + keys (help line) ──
    bh("L-click", Scope::Viewport, "select", "选择"),
    bh(
        "L-drag",
        Scope::Viewport,
        "box select (right-to-left: crossing)",
        "框选（右向左：交叉）",
    ),
    bh("Shift/Ctrl+L-click", Scope::Viewport, "add", "加选"),
    bh("Ctrl+Shift+L-click", Scope::Viewport, "remove", "减选"),
    bh("M-drag", Scope::Viewport, "pan", "平移"),
    bh("Shift+M-drag", Scope::Viewport, "orbit", "旋转"),
    bh("R-drag", Scope::Viewport, "pan", "平移"),
    bh("Wheel", Scope::Viewport, "zoom", "缩放"),
    bch(
        "Z",
        Scope::Viewport,
        "zoom window",
        "窗口缩放",
        "view.zoom_window",
    ),
    bch(
        "Shift+Z",
        Scope::Viewport,
        "previous view",
        "上一视图",
        "view.previous",
    ),
    bch("R", Scope::Viewport, "reset", "重置视图", "view.reset"),
    bch("F", Scope::Viewport, "fit", "全图", "view.fit"),
    bch(
        "Shift+F",
        Scope::Viewport,
        "zoom to selection",
        "缩放至选择集",
        "view.zoom_selection",
    ),
    bh("1-7", Scope::Viewport, "views", "标准视图"),
    bh("R-click", Scope::Viewport, "menu", "菜单"),
    bch(
        "Esc",
        Scope::Viewport,
        "clear selection",
        "清除选择",
        "edit.clear_selection",
    ),
    // Standard-view number keys (command metadata cross-check; the
    // help line shows them compactly as 1-7 above).
    bc(
        "1",
        Scope::Viewport,
        "iso view",
        "轴测视图",
        "view.standard.iso",
    ),
    bc(
        "2",
        Scope::Viewport,
        "front view",
        "前视图",
        "view.standard.front",
    ),
    bc(
        "3",
        Scope::Viewport,
        "top view",
        "顶视图",
        "view.standard.top",
    ),
    bc(
        "4",
        Scope::Viewport,
        "right view",
        "右视图",
        "view.standard.right",
    ),
    bc(
        "5",
        Scope::Viewport,
        "back view",
        "后视图",
        "view.standard.back",
    ),
    bc(
        "6",
        Scope::Viewport,
        "left view",
        "左视图",
        "view.standard.left",
    ),
    bc(
        "7",
        Scope::Viewport,
        "bottom view",
        "底视图",
        "view.standard.bottom",
    ),
    // ── Polygon select ──
    b("L-click", Scope::Polygon, "add vertex", "添加顶点"),
    b("Enter", Scope::Polygon, "close polygon", "闭合多边形"),
    b("Backspace", Scope::Polygon, "undo vertex", "撤销顶点"),
    b("Esc", Scope::Polygon, "cancel", "取消"),
    // ── Direct modeling (M1) ──
    b("L-click", Scope::Modeling, "place point", "放置点"),
    b(
        "R-click",
        Scope::Modeling,
        "finish chain / close plate",
        "结束链/闭合板",
    ),
    b(
        "Enter",
        Scope::Modeling,
        "finish chain / close plate",
        "结束链/闭合板",
    ),
    b("Backspace", Scope::Modeling, "undo vertex", "撤销顶点"),
    b(
        "Esc",
        Scope::Modeling,
        "cancel, then selection mode",
        "取消，再按回选择模式",
    ),
    // ── Command palette ──
    b("Enter", Scope::Palette, "execute", "执行"),
    b("Esc", Scope::Palette, "close", "关闭"),
    b("\u{2191}/\u{2193}", Scope::Palette, "move", "移动选择"),
    b("Tab", Scope::Palette, "move", "移动选择"),
    // ── Dialog footer ──
    b(
        "Enter",
        Scope::Dialog,
        "confirm primary button (no text-edit focus)",
        "确认主按钮（无文本编辑焦点时）",
    ),
    b("Esc", Scope::Dialog, "close dialog", "关闭对话框"),
    // ── Stage slider ──
    bc(
        "\u{2190}",
        Scope::Stage,
        "previous stage step",
        "上一施工阶段步",
        "results.stage_prev",
    ),
    bc(
        "\u{2192}",
        Scope::Stage,
        "next stage step",
        "下一施工阶段步",
        "results.stage_next",
    ),
];

/// Generated viewport bottom help line in the current UI language:
/// `keys: action` pairs joined by ` | `, from the `in_help` bindings.
pub fn help_line() -> String {
    let zh = viewport_poc::i18n::is_zh();
    BINDINGS
        .iter()
        .filter(|x| x.in_help)
        .map(|x| format!("{}: {}", x.keys, if zh { x.action_zh } else { x.action_en }))
        .collect::<Vec<_>>()
        .join(" | ")
}

/// Help line while a polygon selection is being drawn.
pub fn polygon_help_line() -> String {
    if viewport_poc::i18n::is_zh() {
        "多边形选择：左键添加顶点 | 点击首顶点/双击/Enter/右键闭合 | \
         Backspace 撤销顶点 | Shift/Ctrl 加选 | Ctrl+Shift 减选 | Esc 取消"
            .into()
    } else {
        "Polygon select: L-click: add vertex | click first vertex / double-click / Enter / \
         R-click: close | Backspace: undo vertex | Shift/Ctrl: add | Ctrl+Shift: remove | \
         Esc: cancel"
            .into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::commands::Command;
    use std::collections::HashSet;

    /// No two bindings share keys within one scope (context-dependent
    /// reuse across scopes — Enter, Esc — is intentional).
    #[test]
    fn no_conflicts_within_a_scope() {
        let mut seen: HashSet<(Scope, &str)> = HashSet::new();
        for x in BINDINGS {
            assert!(
                seen.insert((x.scope, x.keys)),
                "conflict: {:?} {}",
                x.scope,
                x.keys
            );
        }
    }

    /// Every command with shortcut metadata is registered here with
    /// the same keys, and every registered command id exists with
    /// matching metadata (Ctrl+Shift+Z is the documented redo alias
    /// without its own metadata entry).
    #[test]
    fn command_shortcut_metadata_cross_check() {
        for cmd in Command::ALL {
            if let Some(keys) = cmd.shortcut() {
                let id = cmd.id();
                assert!(
                    BINDINGS
                        .iter()
                        .any(|x| x.command_id == Some(id.as_str()) && x.keys == keys),
                    "{id} shortcut {keys} missing from binding table"
                );
            }
        }
        for x in BINDINGS {
            if let Some(id) = x.command_id {
                let cmd = Command::by_id(id).unwrap_or_else(|| panic!("unknown command {id}"));
                if x.keys == "Ctrl+Shift+Z" {
                    continue; // redo alias, metadata shows Ctrl+Y
                }
                assert_eq!(cmd.shortcut(), Some(x.keys), "{id}");
            }
        }
    }

    /// Manual chapter 9 lists every binding's keys (consistency test;
    /// the manual table is generated from this registry by hand and
    /// this test keeps it from drifting).
    #[test]
    fn manual_chapter_9_lists_every_binding() {
        let manual = include_str!("../../../../docs/09-快捷键.md");
        for x in BINDINGS {
            // The help-line compact forms are listed expanded in the
            // manual table; check the canonical key token.
            let token = match x.keys {
                "Shift/Ctrl+L-click" | "Ctrl+Shift+L-click" => "L-click",
                "1-7" => "1",
                other => other,
            };
            assert!(
                manual.contains(token),
                "manual ch.9 missing {} ({:?})",
                x.keys,
                x.scope
            );
        }
        assert!(manual.contains("313"), "manual command count updated");
    }

    #[test]
    fn help_line_is_generated_bilingual() {
        let _guard = crate::ui::LANG_TEST_LOCK.lock().unwrap();
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::En);
        let en = help_line();
        assert!(en.contains("Shift+F: zoom to selection"), "{en}");
        assert!(en.contains("L-drag: box select"), "{en}");
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::Zh);
        let zh = help_line();
        assert!(zh.contains("Shift+F: 缩放至选择集"), "{zh}");
        assert!(zh.contains("框选"), "{zh}");
        viewport_poc::i18n::set_lang(viewport_poc::i18n::Lang::Zh);
    }
}
