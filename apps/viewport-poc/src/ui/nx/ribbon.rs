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
use viewport_poc::trf;
use viewport_poc::i18n::trs;

/// Height of one command row inside a panel.
const ROW_H: f32 = 19.0;
/// Command rows per panel column (Civil NX stacks small buttons three high).
const ROWS: usize = 3;
/// Caption font size under each panel.
const CAPTION_SIZE: f32 = 10.0;
/// Command text size.
const ITEM_SIZE: f32 = 11.5;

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
pub fn show_ribbon(app: &mut ViewportApp, ctx: &egui::Context) {
    sync_tab_with_module(app);
    egui::TopBottomPanel::top("nx_ribbon").show(ctx, |ui| {
        // ── Tab row ──
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            file_button(app, ui);
            ui.add_space(4.0);
            for (i, tab) in TABS.iter().enumerate() {
                let selected = app.nx_tab == i;
                let text = egui::RichText::new(trs(tab.name)).size(theme::TEXT_BODY);
                let text = if selected { text.strong() } else { text };
                if ui.add(egui::SelectableLabel::new(selected, text)).clicked() {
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
        ui.add_space(1.0);
        // ── Panel row ──
        let tab = TABS[app.nx_tab.min(TABS.len() - 1)];
        egui::ScrollArea::horizontal()
            .id_salt("nx_ribbon_panels")
            .auto_shrink([false, true])
            .show(ui, |ui| {
                ui.horizontal_top(|ui| {
                    if tab.has_modes() {
                        mode_selector(app, ui, &tab);
                        ui.separator();
                    }
                    for (pi, p) in tab.panels(app.nx_mode).iter().enumerate() {
                        if pi > 0 {
                            ui.separator();
                        }
                        panel_group(app, ui, tab.name, p);
                    }
                });
            });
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
                        .on_hover_text(trf!("{d} implemented, {p} partial, {t} placeholders", "{d} 已实现，{p} 部分实现，{t} 占位"));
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
    if resp.clicked() {
        ui.memory_mut(|m| m.toggle_popup(id));
    }
    egui::popup::popup_below_widget(
        ui,
        id,
        &resp,
        egui::PopupCloseBehavior::CloseOnClick,
        |ui| {
            ui.set_min_width(220.0);
            for (pi, p) in FILE_MENU.panels(0).iter().enumerate() {
                if pi > 0 {
                    ui.separator();
                }
                for item in p.items {
                    let path = trf!("File \u{203a} {} \u{203a} {}", "文件 › {} › {}", tr(p.name), tr(item.label));
                    if menu_entry(app, ui, item, tr(item.label)).clicked() {
                        activate(app, ui.ctx(), path, *item);
                    }
                }
            }
        },
    );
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
    let path = format!("{} \u{203a} {} \u{203a} {}", tr(tab), tr(panel), tr(item.label));
    let label = if item.sub.is_empty() {
        tr(item.label).to_string()
    } else {
        format!("{} \u{2026}", tr(item.label))
    };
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
    if resp.clicked() {
        ui.memory_mut(|m| m.toggle_popup(id));
    }
    egui::popup::popup_below_widget(
        ui,
        id,
        &resp,
        egui::PopupCloseBehavior::CloseOnClick,
        |ui| {
            ui.set_min_width(180.0);
            if menu_entry(app, ui, item, tr(item.label)).clicked() {
                activate(app, ui.ctx(), path.clone(), *item);
            }
            ui.separator();
            for sub in item.sub {
                let sub_item = registry::todo(sub, item.phase.max(1));
                if menu_entry(app, ui, &sub_item, tr(sub)).clicked() {
                    activate(app, ui.ctx(), format!("{path} \u{203a} {}", tr(sub)), sub_item);
                }
            }
        },
    );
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
                "\nPartially implemented (completion planned P{})", "\n部分实现（计划 P{} 完成）",
                item.phase
            ));
        }
        Status::Todo => {
            t.push_str(&trf!("\nNot implemented (planned P{})", "\n未实现（计划 P{}）", item.phase));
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
                painter.circle_filled(c, 2.2, theme::STALE_C);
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
    if let Some((marker, c)) = status_marker(item.status, weak) {
        job.append(marker, 6.0, egui::TextFormat::simple(font, c));
    }
    ui.add(egui::Button::new(job).frame(false))
        .on_hover_text(trs(tooltip(app, item)))
}

/// Text marker + colour for a status (`None` for implemented items).
pub(crate) fn status_marker(
    status: Status,
    weak: egui::Color32,
) -> Option<(&'static str, egui::Color32)> {
    match status {
        Status::Done => None,
        Status::Partial => Some(("\u{2022}", theme::STALE_C)),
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
                "{path} \u{2014} not implemented yet (planned P{})", "{path} — 尚未实现（计划 P{}）",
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
        .id(egui::Id::new("nx_placeholder_dialog"))
        .collapsible(false)
        .resizable(false)
        .open(&mut open)
        .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
        .show(ctx, |ui| {
            ui.label(theme::header(tr(info.item.label)));
            ui.label(theme::small(&info.path).color(ui.visuals().weak_text_color()));
            ui.separator();
            ui.label(trf!(
                "This MIDAS Civil NX command is a placeholder.\nPlanned in roadmap phase P{}.", "此 MIDAS Civil NX 命令为占位。\n计划在路线图阶段 P{} 实现。",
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
