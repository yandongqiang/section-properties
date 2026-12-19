//! MIDAS Civil NX-style ribbon: the application (**File**) button, the main
//! tab row and the active tab's panels.
//!
//! All content comes from [`registry`]; this module only draws it.  A
//! placeholder ([`Status::Todo`]) is dimmed, carries a "Not implemented"
//! tooltip and, when clicked, opens the placeholder dialog
//! ([`show_placeholder_dialog`]) and logs a message — it never changes the
//! model.

use egui;

use viewport_poc::app_state::AppMessage;

use super::registry::{self, FILE_MENU, NxItem, NxPanel, Status, TABS};
use crate::ViewportApp;
use crate::ui::theme;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Height of one command row inside a panel.
const ROW_H: f32 = 19.0;
/// Command rows per panel column (Civil NX stacks small buttons three high).
const ROWS: usize = 3;
/// Caption font size under each panel.
const CAPTION_SIZE: f32 = 10.0;
/// Command text size.
const ITEM_SIZE: f32 = 11.5;
/// Tab-row button height (GUI round G1: one consistent height for the
/// File / 首页 / tab buttons).
const TAB_H: f32 = 24.0;

/// The placeholder currently shown in the "Not implemented" dialog.
#[derive(Debug, Clone)]
pub struct PlaceholderInfo {
    /// `Tab › Panel › Command` path.
    pub path: String,
    pub item: NxItem,
}

/// Keep the ribbon tab in step with the active work module: when the module
/// was switched elsewhere (palette, tree, inspector) and the current tab
/// belongs to a different module, jump to the module's first tab.
pub fn sync_tab_with_module(app: &mut ViewportApp) {
    let current = TABS.get(app.nx_tab).and_then(|t| t.module);
    if current.is_some()
        && current != Some(app.module)
        && let Some(i) = registry::tab_for_module(app.module)
    {
        app.nx_tab = i;
        app.nx_mode = 0;
    }
}

/// Draw the ribbon as a top panel.
pub fn show_ribbon(app: &mut ViewportApp, root: &mut egui::Ui) {
    sync_tab_with_module(app);
    egui::Panel::top("nx_ribbon").show(root, |ui| {
        // ── Tab row ──
        // GUI round G1: tabs are grouped by engineering workflow stage
        // （建模 → 荷载 → 分析 → 设计 → 结果 → 工具， see
        // `registry::display_order`) with a small stage label before each
        // group; the registry order itself is unchanged and no tab is
        // removed.  The row scrolls horizontally on narrow windows
        // instead of cutting tabs off.
        egui::ScrollArea::horizontal()
            .id_salt("nx_ribbon_tabs")
            .auto_shrink([false, true])
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    file_button(app, ui);
                    // 首页 (start page) — chrome button, not a registry
                    // command, so the 301-command registry is unchanged.
                    let home = egui::RichText::new(trf!("Start", "首页")).size(theme::TEXT_BODY);
                    if ui
                        .add(
                            egui::Button::selectable(app.start_open, home)
                                .min_size(egui::vec2(0.0, TAB_H)),
                        )
                        .on_hover_text(trf!(
                            "Start page: recent files, samples, wizards",
                            "开始页：最近文件、示例模型、向导"
                        ))
                        .clicked()
                    {
                        super::super::startpage::open(app);
                    }
                    ui.add_space(4.0);
                    let mut last_stage: Option<registry::WorkflowStage> = None;
                    for i in registry::display_order() {
                        let tab = &TABS[i];
                        let stage =
                            registry::tab_stage(tab.name).unwrap_or(registry::WorkflowStage::Tools);
                        if last_stage != Some(stage) {
                            if last_stage.is_some() {
                                ui.separator();
                            }
                            ui.label(
                                theme::small(trs(stage.label()))
                                    .color(ui.visuals().weak_text_color()),
                            );
                            last_stage = Some(stage);
                        }
                        let selected = app.nx_tab == i;
                        let text = egui::RichText::new(trs(tab.name)).size(theme::TEXT_BODY);
                        let text = if selected { text.strong() } else { text };
                        if ui
                            .add(
                                egui::Button::selectable(selected, text)
                                    .min_size(egui::vec2(0.0, TAB_H)),
                            )
                            .clicked()
                        {
                            if app.nx_tab != i {
                                app.nx_mode = 0;
                            }
                            app.nx_tab = i;
                            if let Some(m) = tab.module {
                                app.module = m;
                            }
                        }
                    }
                });
            });
        ui.add_space(1.0);
        // ── Panel row ──
        let tab = TABS[app.nx_tab.min(TABS.len() - 1)];
        let panels = tab.panels(app.nx_mode);
        // Panels that do not fit the window collapse — rightmost first — to
        // a single drop-down button (like an Office ribbon), so every group
        // stays reachable instead of being cut off at the window edge.  The
        // scroll area only remains as a last resort for extremely narrow
        // windows where even the collapsed row does not fit.
        let collapsed = collapse_plan(ui, &tab, panels, ui.available_width());
        egui::ScrollArea::horizontal()
            .id_salt("nx_ribbon_panels")
            .auto_shrink([false, true])
            .show(ui, |ui| panel_row(app, ui, &tab, panels, &collapsed));
    });
}

/// The panel row of `tab` (mode selector + panels, `collapsed` ones as
/// drop-down buttons).
fn panel_row(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    tab: &registry::NxTab,
    panels: &[NxPanel],
    collapsed: &[bool],
) -> egui::Rect {
    ui.horizontal_top(|ui| {
        if tab.has_modes() {
            mode_selector(app, ui, tab);
            ui.separator();
        }
        for (pi, p) in panels.iter().enumerate() {
            if pi > 0 {
                ui.separator();
            }
            if collapsed.get(pi).copied().unwrap_or(false) {
                collapsed_group(app, ui, tab.name, p);
            } else {
                panel_group(app, ui, tab.name, p);
            }
        }
    })
    .response
    .rect
}

/// Display label of a ribbon command (drop-downs get a trailing ellipsis).
fn item_label(item: &NxItem) -> String {
    if item.sub.is_empty() {
        tr(item.label).to_string()
    } else {
        format!("{} \u{2026}", tr(item.label))
    }
}

/// Text width of `s` at `size` (points).
fn text_w(ui: &egui::Ui, s: &str, size: f32) -> f32 {
    ui.painter()
        .layout_no_wrap(
            s.to_owned(),
            egui::FontId::proportional(size),
            egui::Color32::WHITE,
        )
        .size()
        .x
}

/// Width of one command button (see [`paint_item`]).
fn item_w(ui: &egui::Ui, item: &NxItem) -> f32 {
    text_w(ui, &item_label(item), ITEM_SIZE) + 10.0 + 8.0
}

/// Width a panel needs fully expanded ([`panel_group`]).
pub(crate) fn panel_width(ui: &egui::Ui, p: &NxPanel) -> f32 {
    let cols: Vec<f32> = p
        .items
        .chunks(ROWS)
        .map(|c| c.iter().map(|i| item_w(ui, i)).fold(0.0, f32::max))
        .collect();
    cols.iter().sum::<f32>() + 2.0 * cols.len().saturating_sub(1) as f32
}

/// Width of a panel collapsed to one drop-down button ([`collapsed_group`]).
pub(crate) fn collapsed_width(ui: &egui::Ui, p: &NxPanel) -> f32 {
    (text_w(ui, trs(p.name), ITEM_SIZE) + 16.0).max(46.0)
}

/// Which panels to collapse so the row fits `avail` points: widest first
/// until the row fits, then any collapsed group that fits again is
/// re-expanded (left to right), so no space is wasted.
pub(crate) fn collapse_plan(
    ui: &egui::Ui,
    tab: &registry::NxTab,
    panels: &[NxPanel],
    avail: f32,
) -> Vec<bool> {
    let sep = ui.spacing().item_spacing.x * 2.0 + 6.0;
    let full: Vec<f32> = panels.iter().map(|p| panel_width(ui, p)).collect();
    let small: Vec<f32> = panels.iter().map(|p| collapsed_width(ui, p)).collect();
    // Row = panels separated by `gap | separator | gap`.
    let mut total = full.iter().sum::<f32>() + sep * panels.len().saturating_sub(1) as f32;
    if tab.has_modes() {
        // Mode combo (150 + frame / arrow) + its separator.
        total += 150.0 + 2.0 * ui.spacing().button_padding.x + ui.spacing().icon_width + sep;
    }
    // Margin for the scroll area / panel frame.
    let avail = avail - 12.0;
    let mut out = vec![false; panels.len()];
    if total <= avail {
        return out;
    }
    // Collapse the widest groups first (fewest buttons hidden for the
    // space won; ties: rightmost first)…
    let mut order: Vec<usize> = (0..panels.len()).filter(|&i| small[i] < full[i]).collect();
    order.sort_by(|&a, &b| {
        (full[b] - small[b])
            .total_cmp(&(full[a] - small[a]))
            .then(b.cmp(&a))
    });
    for &i in &order {
        if total <= avail {
            break;
        }
        out[i] = true;
        total -= full[i] - small[i];
    }
    // …then re-expand, left to right, any collapsed group that fits again
    // in the space the others freed.
    for i in 0..panels.len() {
        if out[i] && total + full[i] - small[i] <= avail {
            out[i] = false;
            total += full[i] - small[i];
        }
    }
    out
}

/// A panel collapsed to one drop-down button with its caption; the menu
/// lists the panel's commands (drop-down commands as sub-menus).
fn collapsed_group(app: &mut ViewportApp, ui: &mut egui::Ui, tab: &str, p: &NxPanel) {
    ui.vertical(|ui| {
        let w = collapsed_width(ui, p);
        let (rect, resp) = ui.allocate_exact_size(
            egui::vec2(w, ROW_H * ROWS as f32 + 2.0),
            egui::Sense::click(),
        );
        let visuals = ui.visuals().clone();
        if ui.is_rect_visible(rect) {
            let painter = ui.painter();
            let fill = if resp.hovered() {
                visuals.widgets.hovered.weak_bg_fill
            } else {
                visuals.widgets.inactive.weak_bg_fill
            };
            painter.rect_filled(rect.shrink(1.0), 3.0, fill);
            let galley = painter.layout_no_wrap(
                trs(p.name).to_string(),
                egui::FontId::proportional(ITEM_SIZE),
                visuals.text_color(),
            );
            let pos = egui::pos2(rect.center().x - galley.size().x * 0.5, rect.top() + 9.0);
            painter.galley(pos, galley, visuals.text_color());
            // Down-pointing triangle (drawn, not a glyph: not every bundled
            // font has U+25BE).
            let c = egui::pos2(rect.center().x, rect.bottom() - 13.0);
            painter.add(egui::Shape::convex_polygon(
                vec![
                    c + egui::vec2(-4.0, -2.0),
                    c + egui::vec2(4.0, -2.0),
                    c + egui::vec2(0.0, 3.0),
                ],
                visuals.text_color(),
                egui::Stroke::NONE,
            ));
        }
        let resp = resp.on_hover_text(trf!(
            "{} — collapsed to fit the window; click for its commands",
            "{}——窗口较窄已折叠，单击展开命令",
            trs(p.name)
        ));
        let id = ui.make_persistent_id(("nx_collapsed", tab, p.name));
        egui::Popup::menu(&resp)
            .id(id)
            .close_behavior(egui::PopupCloseBehavior::CloseOnClick)
            .show(|ui| {
                ui.set_min_width(200.0);
                for item in p.items {
                    let path = format!(
                        "{} \u{203a} {} \u{203a} {}",
                        tr(tab),
                        tr(p.name),
                        tr(item.label)
                    );
                    if item.sub.is_empty() {
                        if menu_entry(app, ui, item, tr(item.label)).clicked() {
                            activate(app, ui.ctx(), path, *item);
                        }
                    } else {
                        ui.menu_button(item_label(item), |ui| {
                            ui.set_min_width(180.0);
                            if menu_entry(app, ui, item, tr(item.label)).clicked() {
                                activate(app, ui.ctx(), path.clone(), *item);
                            }
                            ui.separator();
                            for sub in item.sub {
                                let sub_item = registry::sub_item(item, sub);
                                if menu_entry(app, ui, &sub_item, tr(sub)).clicked() {
                                    activate(
                                        app,
                                        ui.ctx(),
                                        format!("{path} \u{203a} {}", tr(sub)),
                                        sub_item,
                                    );
                                }
                            }
                        });
                    }
                }
            });
        caption_under(ui, p.name, w);
    });
}

/// Civil NX's *Load Type* / *Result Type* selector: picks which panel set
/// of a mode-switching tab is shown.
fn mode_selector(app: &mut ViewportApp, ui: &mut egui::Ui, tab: &registry::NxTab) {
    let caption = if tab.name == "Results" {
        "Result Type"
    } else {
        "Load Type"
    };
    ui.vertical(|ui| {
        let current = tab.modes.get(app.nx_mode).map_or("", |m| m.name);
        egui::ComboBox::from_id_salt(("nx_mode", tab.name))
            .selected_text(egui::RichText::new(trs(current)).size(ITEM_SIZE))
            .width(150.0)
            .show_ui(ui, |ui| {
                for (i, m) in tab.modes.iter().enumerate() {
                    let (d, p, t) = mode_counts(m);
                    let marker = if d + p == 0 { "  (placeholders)" } else { "" };
                    let marker = tr(marker);
                    ui.selectable_value(&mut app.nx_mode, i, format!("{}{marker}", tr(m.name)))
                        .on_hover_text(trf!(
                            "{d} implemented, {p} partial, {t} placeholders",
                            "{d} 已实现，{p} 部分实现，{t} 占位"
                        ));
                }
            });
        let used = 22.0;
        ui.allocate_space(egui::vec2(1.0, (ROW_H * ROWS as f32 - used).max(0.0)));
        caption_under(ui, caption, 150.0);
    });
}

/// (done, partial, todo) counts of one mode.
fn mode_counts(m: &registry::NxMode) -> (usize, usize, usize) {
    let mut c = (0, 0, 0);
    for p in m.panels {
        for i in p.items {
            match i.status {
                Status::Done => c.0 += 1,
                Status::Partial => c.1 += 1,
                Status::Todo => c.2 += 1,
            }
        }
    }
    c
}

/// The application button (Civil NX's File / application menu).
fn file_button(app: &mut ViewportApp, ui: &mut egui::Ui) {
    let accent = theme::accent(app.dark_mode);
    let text = egui::RichText::new(tr(" File "))
        .size(theme::TEXT_BODY)
        .strong()
        .color(theme::on_accent(app.dark_mode));
    let resp = ui.add(egui::Button::new(text).fill(accent));
    let id = ui.make_persistent_id("nx_file_menu");
    egui::Popup::menu(&resp)
        .id(id)
        .close_behavior(egui::PopupCloseBehavior::CloseOnClick)
        .show(|ui| {
            ui.set_min_width(220.0);
            for (pi, p) in FILE_MENU.panels(0).iter().enumerate() {
                if pi > 0 {
                    ui.separator();
                }
                for item in p.items {
                    let path = trf!(
                        "File \u{203a} {} \u{203a} {}",
                        "文件 › {} › {}",
                        tr(p.name),
                        tr(item.label)
                    );
                    if menu_entry(app, ui, item, tr(item.label)).clicked() {
                        activate(app, ui.ctx(), path, *item);
                    }
                }
            }
        });
}

/// One panel: items laid out in columns of [`ROWS`], caption underneath.
fn panel_group(app: &mut ViewportApp, ui: &mut egui::Ui, tab: &str, p: &NxPanel) {
    ui.vertical(|ui| {
        let items = ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(2.0, 1.0);
            for chunk in p.items.chunks(ROWS) {
                ui.vertical(|ui| {
                    for item in chunk {
                        item_button(app, ui, tab, p.name, item);
                    }
                    // Pad short columns so every panel has the same height.
                    for _ in chunk.len()..ROWS {
                        ui.allocate_space(egui::vec2(1.0, ROW_H));
                    }
                });
            }
        });
        caption_under(ui, p.name, items.response.rect.width());
    });
}

/// Panel caption centred under a block of `width` (without claiming the
/// whole row, which would push the next panels off-screen).
fn caption_under(ui: &mut egui::Ui, caption: &str, width: f32) {
    let text = egui::RichText::new(trs(caption))
        .size(CAPTION_SIZE)
        .color(ui.visuals().weak_text_color());
    ui.allocate_ui_with_layout(
        egui::vec2(width, CAPTION_SIZE + 4.0),
        egui::Layout::top_down(egui::Align::Center),
        |ui| {
            ui.set_max_width(width);
            ui.add(egui::Label::new(text).truncate());
        },
    );
}

/// Draw one ribbon command and run / explain it on click.
fn item_button(app: &mut ViewportApp, ui: &mut egui::Ui, tab: &str, panel: &str, item: &NxItem) {
    let path = format!(
        "{} \u{203a} {} \u{203a} {}",
        tr(tab),
        tr(panel),
        tr(item.label)
    );
    let label = item_label(item);
    let resp = paint_item(app, ui, item, &label);
    if item.sub.is_empty() {
        if resp.clicked() {
            activate(app, ui.ctx(), path, *item);
        }
        return;
    }
    // Drop-down: the command itself first, then its Civil NX sub-entries
    // (placeholders — the registry lists implemented ones as items).
    let id = ui.make_persistent_id(("nx_sub", &path));
    egui::Popup::menu(&resp)
        .id(id)
        .close_behavior(egui::PopupCloseBehavior::CloseOnClick)
        .show(|ui| {
            ui.set_min_width(180.0);
            if menu_entry(app, ui, item, tr(item.label)).clicked() {
                activate(app, ui.ctx(), path.clone(), *item);
            }
            ui.separator();
            for sub in item.sub {
                let sub_item = registry::sub_item(item, sub);
                if menu_entry(app, ui, &sub_item, tr(sub)).clicked() {
                    activate(
                        app,
                        ui.ctx(),
                        format!("{path} \u{203a} {}", tr(sub)),
                        sub_item,
                    );
                }
            }
        });
}

/// Whether `item` is runnable right now, and why not.
fn disabled_reason(app: &ViewportApp, item: &NxItem) -> Option<&'static str> {
    item.command.and_then(|c| app.command_disabled_reason(c))
}

/// Tooltip text for an item.
fn tooltip(app: &ViewportApp, item: &NxItem) -> String {
    let mut t = String::from(tr(item.label));
    match item.status {
        Status::Done => {}
        Status::Partial => {
            t.push_str(&trf!(
                "\nPartially implemented (completion planned P{})",
                "\n部分实现（计划 P{} 完成）",
                item.phase
            ));
        }
        Status::Todo => {
            t.push_str(&trf!(
                "\nNot implemented (planned P{})",
                "\n未实现（计划 P{}）",
                item.phase
            ));
        }
    }
    if !item.note.is_empty() {
        t.push('\n');
        t.push_str(tr(item.note));
    }
    if let Some(reason) = disabled_reason(app, item) {
        t.push_str(&trf!("\nUnavailable: {reason}", "\n不可用：{reason}"));
    }
    t
}

/// Paint a compact ribbon command.  Placeholders are dimmed; partial ones get
/// a small amber marker.
fn paint_item(app: &ViewportApp, ui: &mut egui::Ui, item: &NxItem, label: &str) -> egui::Response {
    let visuals = ui.visuals().clone();
    let runnable = item.status != Status::Todo && disabled_reason(app, item).is_none();
    let color = if runnable {
        visuals.text_color()
    } else {
        visuals.weak_text_color()
    };
    let font = egui::FontId::proportional(ITEM_SIZE);
    let galley = ui.painter().layout_no_wrap(label.to_owned(), font, color);
    let marker_w = 8.0;
    let w = galley.size().x + 10.0 + marker_w;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, ROW_H), egui::Sense::click());
    if ui.is_rect_visible(rect) {
        let painter = ui.painter();
        if resp.hovered() {
            painter.rect_filled(rect, 3.0, visuals.widgets.hovered.weak_bg_fill);
        }
        let text_pos = egui::pos2(rect.left() + 5.0, rect.center().y - galley.size().y * 0.5);
        painter.galley(text_pos, galley, color);
        let c = egui::pos2(rect.right() - marker_w * 0.5 - 1.0, rect.top() + 5.0);
        match item.status {
            Status::Done => {}
            Status::Partial => {
                painter.circle_filled(c, 2.2, theme::partial_color(visuals.dark_mode));
            }
            Status::Todo => {
                painter.circle_stroke(
                    c,
                    2.2,
                    egui::Stroke::new(1.0_f32, visuals.weak_text_color()),
                );
            }
        }
    }
    resp.on_hover_text(trs(tooltip(app, item)))
}

/// Menu-style entry (File menu, drop-downs).
fn menu_entry(app: &ViewportApp, ui: &mut egui::Ui, item: &NxItem, label: &str) -> egui::Response {
    let runnable = item.status != Status::Todo && disabled_reason(app, item).is_none();
    let weak = ui.visuals().weak_text_color();
    let color = if runnable {
        ui.visuals().text_color()
    } else {
        weak
    };
    let font = egui::FontId::proportional(theme::TEXT_BODY);
    let mut job = egui::text::LayoutJob::default();
    job.append(label, 0.0, egui::TextFormat::simple(font.clone(), color));
    if let Some((marker, c)) = status_marker(item.status, weak, ui.visuals().dark_mode) {
        job.append(marker, 6.0, egui::TextFormat::simple(font, c));
    }
    ui.add(egui::Button::new(job).frame(false))
        .on_hover_text(trs(tooltip(app, item)))
}

/// Text marker + colour for a status (`None` for implemented items).
pub(crate) fn status_marker(
    status: Status,
    weak: egui::Color32,
    dark: bool,
) -> Option<(&'static str, egui::Color32)> {
    match status {
        Status::Done => None,
        Status::Partial => Some(("\u{2022}", theme::partial_color(dark))),
        Status::Todo => Some(("\u{25cb}", weak)),
    }
}

/// Run an item: implemented / partial ones dispatch their command through the
/// shared [`ViewportApp::execute_command`]; placeholders open the dialog.
pub(crate) fn activate(app: &mut ViewportApp, ctx: &egui::Context, path: String, item: NxItem) {
    match (item.status, item.command) {
        (Status::Done | Status::Partial, Some(cmd)) => app.execute_command(cmd, ctx),
        (Status::Partial, None) => {
            // Available through direct viewport interaction only.
            app.messages
                .push(AppMessage::info(format!("{path}: {}", tr(item.note))));
        }
        _ => {
            app.messages.push(AppMessage::info(trf!(
                "{path} \u{2014} not implemented yet (planned P{})",
                "{path} — 尚未实现（计划 P{}）",
                item.phase
            )));
            app.nx_placeholder = Some(PlaceholderInfo { path, item });
        }
    }
}

/// The "Not implemented" dialog for the last clicked placeholder.
pub fn show_placeholder_dialog(app: &mut ViewportApp, ctx: &egui::Context) {
    let Some(info) = app.nx_placeholder.clone() else {
        return;
    };
    let mut open = true;
    let mut close = false;
    egui::Window::new(tr("Not implemented"))
        .id(egui::Id::unique("nx_placeholder_dialog"))
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show(ctx, |ui| {
            ui.label(theme::header(tr(info.item.label)));
            ui.label(theme::small(&info.path).color(ui.visuals().weak_text_color()));
            ui.separator();
            ui.label(trf!(
                "This MIDAS Civil NX command is a placeholder.\nPlanned in roadmap phase P{}.",
                "此 MIDAS Civil NX 命令为占位。\n计划在路线图阶段 P{} 实现。",
                info.item.phase
            ));
            if !info.item.note.is_empty() {
                ui.label(trs(info.item.note));
            }
            ui.add_space(6.0);
            ui.vertical_centered(|ui| {
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if !open || close {
        app.nx_placeholder = None;
    }
}

#[cfg(test)]
mod fit_tests {
    use super::*;
    use viewport_poc::i18n::{Lang, lang, set_lang};
    use viewport_poc::persistence;

    use crate::ui::LANG_TEST_LOCK as LOCK;

    fn app() -> ViewportApp {
        ViewportApp::new(
            persistence::AppSettings::default(),
            std::env::temp_dir().join("sp-ribbon-fit-test-settings.json"),
            None,
        )
    }

    /// Lay out every tab / mode's panel row at `width` and return
    /// `(tab, mode, row width, all collapsed)` for each.
    fn rows(width: f32) -> Vec<(String, usize, f32, f32, bool, bool)> {
        let ctx = egui::Context::default();
        crate::ui::fonts::install(&ctx);
        let mut app = app();
        let mut out = Vec::new();
        for _ in 0..2 {
            out.clear();
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(width, 800.0),
                )),
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                crate::ui::theme::apply_theme(root.ctx(), true);
                egui::CentralPanel::default().show(root, |ui| {
                    let avail = ui.available_width();
                    for tab in TABS.iter() {
                        for mode in 0..tab.modes.len().max(1) {
                            let panels = tab.panels(mode);
                            let plan = collapse_plan(ui, tab, panels, avail);
                            let r = ui
                                .scope(|ui| {
                                    egui::ScrollArea::horizontal()
                                        .id_salt((tab.name, mode))
                                        .show(ui, |ui| panel_row(&mut app, ui, tab, panels, &plan))
                                        .inner
                                })
                                .inner;
                            // No wasted space: re-expanding any collapsed
                            // group would overflow the row.
                            let tight =
                                panels.iter().zip(&plan).filter(|(_, c)| **c).all(|(p, _)| {
                                    r.width() + panel_width(ui, p) - collapsed_width(ui, p)
                                        > avail - 12.0
                                });
                            out.push((
                                tab.name.to_string(),
                                mode,
                                r.width(),
                                avail,
                                plan.iter().all(|c| *c),
                                tight,
                            ));
                        }
                    }
                });
            }));
        }
        out
    }

    /// Item 3 (polish round): no ribbon tab overflows the window at 1280 or
    /// 1600 px in either language — groups that do not fit collapse to
    /// drop-down buttons instead of being cut off.
    #[test]
    fn every_ribbon_tab_fits_at_1280_and_1600_in_both_languages() {
        let _g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let prev = lang();
        let mut bad = Vec::new();
        for l in [Lang::En, Lang::Zh] {
            set_lang(l);
            for w in [1280.0, 1600.0] {
                for (tab, mode, rw, avail, all, tight) in rows(w) {
                    if rw > avail + 0.5 && !all {
                        bad.push(format!("{l:?} {w}: {tab}[{mode}] {rw:.0} > {avail:.0}"));
                    }
                    if !tight {
                        bad.push(format!(
                            "{l:?} {w}: {tab}[{mode}] collapses a group that would fit"
                        ));
                    }
                }
            }
        }
        set_lang(prev);
        assert!(bad.is_empty(), "overflowing ribbon rows: {bad:#?}");
    }

    /// The width estimate used for the collapse plan matches the real
    /// layout of an expanded panel.
    #[test]
    fn panel_width_estimate_matches_layout() {
        let _g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let ctx = egui::Context::default();
        crate::ui::fonts::install(&ctx);
        let mut app = app();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(4000.0, 800.0),
            )),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            crate::ui::theme::apply_theme(root.ctx(), true);
            egui::CentralPanel::default().show(root, |ui| {
                for tab in TABS.iter() {
                    for p in tab.panels(0) {
                        let est = panel_width(ui, p);
                        let real = ui
                            .horizontal_top(|ui| panel_group(&mut app, ui, tab.name, p))
                            .response
                            .rect
                            .width();
                        assert!(
                            (est - real).abs() < 1.0,
                            "{} › {}: est {est} real {real}",
                            tab.name,
                            p.name
                        );
                    }
                }
            });
        }));
    }
}
