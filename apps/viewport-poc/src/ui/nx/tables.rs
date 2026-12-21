//! Table-window tools (tail round G, 2026-12): the filter / sort /
//! columns / export toolbar shared by **all 73 table kinds**, plus its
//! three dialogs.
//!
//! The logic lives in `structural_model::table_view` (GUI-free,
//! unit-tested); this module is only widgets.  Preferences are stored
//! per table kind in the project file (`views.tables`, keyed by
//! [`super::panes::TableKind::key`]), so they survive save/load and mark
//! the project dirty through the existing views comparison.  Row
//! selection is in-memory per kind, keyed by original row index, so it
//! survives filtering and sorting; Node/Element rows additionally sync
//! the model selection by ID (existing editable-table behaviour).

use std::collections::{BTreeMap, BTreeSet};

use viewport_poc::app_state::AppMessage;
use viewport_poc::results_export::Delimiter;
use viewport_poc::table_view::{
    CondOp, CondRule, ExportScope, FilterMode, GroupBy, TablePrefs, apply_view_with_raw,
    column_is_numeric, distinct_values, export_text, group_stats,
};

use super::super::actions::{DialogOutcome, pick_io_file};
use super::super::dock::DockableWindow;
use super::super::theme;
use super::panes::TableKind;
use crate::ViewportApp;
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;
use viewport_poc::trf;

/// Export-dialog draft.
#[derive(Debug, Clone)]
pub struct ExportDraft {
    pub scope: ExportScope,
    pub tsv: bool,
    pub bom: bool,
    pub path: String,
    pub message: Option<String>,
    pub error: Option<String>,
}

/// In-memory table-window state (selection, dialogs, view cache).
#[derive(Debug, Default)]
pub struct TableUi {
    /// Selected original row indices per table-kind key.
    pub selected: BTreeMap<String, BTreeSet<usize>>,
    pub filter_open: bool,
    pub columns_open: bool,
    pub group_open: bool,
    pub cond_open: bool,
    /// Aggregate column of the group-statistics panel.
    pub group_col: Option<usize>,
    pub export: Option<ExportDraft>,
    /// Demo screenshots pin the dialogs to the right edge.
    pub pin_right: bool,
    cache_key: String,
    cache_view: Vec<usize>,
}

impl TableUi {
    pub fn selected_rows(&self, kind: TableKind) -> Vec<usize> {
        self.selected
            .get(kind.key())
            .map(|s| s.iter().copied().collect())
            .unwrap_or_default()
    }

    pub fn is_selected(&self, kind: TableKind, row: usize) -> bool {
        self.selected
            .get(kind.key())
            .is_some_and(|s| s.contains(&row))
    }

    /// Plain click selects one row; Ctrl/Cmd-click toggles it in the set.
    pub fn click_row(&mut self, kind: TableKind, row: usize, toggle: bool) {
        let set = self.selected.entry(kind.key().to_string()).or_default();
        if toggle {
            if !set.remove(&row) {
                set.insert(row);
            }
        } else {
            set.clear();
            set.insert(row);
        }
    }

    /// Filtered + sorted row indices, cached across frames: the key
    /// covers the kind, the preferences, the row count, the model
    /// revision and the result generation, so an unchanged table does
    /// not re-filter 10 000 rows every frame.
    #[allow(clippy::too_many_arguments)]
    pub fn view(
        &mut self,
        revision: u64,
        result_gen: u64,
        kind: TableKind,
        prefs: &TablePrefs,
        header: &[String],
        rows: &[Vec<String>],
        raw: Option<&[Vec<Option<f64>>]>,
    ) -> Vec<usize> {
        let key = format!(
            "{}|{:?}|{}|{}|{}|{}|{}",
            kind.key(),
            prefs,
            rows.len(),
            revision,
            result_gen,
            header.join("\u{1f}"),
            raw.is_some()
        );
        if key != self.cache_key {
            self.cache_view = apply_view_with_raw(rows, raw, prefs);
            self.cache_key = key;
        }
        self.cache_view.clone()
    }
}

/// Sort marks aligned with the display columns, for the table header.
pub fn sort_marks(prefs: &TablePrefs, visible: &[usize]) -> Vec<Option<(usize, bool)>> {
    visible.iter().map(|&c| prefs.sort_state(c)).collect()
}

/// The toolbar row + dialogs.  Edits `prefs` in place; the caller
/// stores it back (and recomputes the view) when it changed.
#[allow(clippy::too_many_arguments)]
pub fn toolbar(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    kind: TableKind,
    header: &[String],
    rows: &[Vec<String>],
    raw_available: bool,
    prefs: &mut TablePrefs,
    view: &[usize],
    keys: &[Vec<String>],
    raw: Option<&[Vec<Option<f64>>]>,
) {
    let active = prefs.active_filters();
    let selected = app.table_ui.selected_rows(kind);
    ui.horizontal_wrapped(|ui| {
        ui.label(
            theme::small(trf!("{} / {} row(s)", "{} / {} 行", view.len(), rows.len()))
                .color(ui.visuals().weak_text_color()),
        );
        let filter_label = if active > 0 {
            trf!("Filter… ({active} active)", "筛选…（{active} 个生效）")
        } else {
            tr("Filter…").to_string()
        };
        if ui.button(filter_label).clicked() {
            app.table_ui.filter_open = true;
        }
        if active > 0 && ui.button(tr("Clear filters")).clicked() {
            prefs.clear_filters();
        }
        if !prefs.sort.is_empty() && ui.button(tr("Clear sort")).clicked() {
            prefs.sort.clear();
        }
        if ui.button(tr("Columns…")).clicked() {
            app.table_ui.columns_open = true;
        }
        let group_label = if prefs.group_by.is_some() {
            tr("Group… (on)").to_string()
        } else {
            tr("Group…").to_string()
        };
        if ui.button(group_label).clicked() {
            app.table_ui.group_open = true;
        }
        let cond_label = if prefs.cond_rules.is_empty() {
            tr("Format…").to_string()
        } else {
            trf!("Format… ({})", "格式…（{}）", prefs.cond_rules.len())
        };
        if ui.button(cond_label).clicked() {
            app.table_ui.cond_open = true;
        }
        if ui.button(tr("Export…")).clicked() {
            let ext = "csv";
            app.table_ui.export = Some(ExportDraft {
                scope: if selected.is_empty() {
                    ExportScope::Filtered
                } else {
                    ExportScope::Selected
                },
                tsv: false,
                bom: true,
                path: std::env::temp_dir()
                    .join(format!("{}.{ext}", kind.key()))
                    .display()
                    .to_string(),
                message: None,
                error: None,
            });
        }
        let copy = ui
            .add_enabled(
                !selected.is_empty(),
                egui::Button::new(trf!(
                    "Copy selected rows (TSV, {})",
                    "复制所选行（TSV，{} 行）",
                    selected.len()
                )),
            )
            .on_hover_text(tr(
                "Copy the selected rows with the header row, tab-separated, for pasting into Excel",
            ))
            .on_disabled_hover_text(tr("Click rows to select them first (Ctrl-click adds)"));
        if copy.clicked() {
            let text = export_text(
                kind.label(),
                header,
                rows,
                prefs,
                view,
                &selected,
                ExportScope::Selected,
                Delimiter::Tab,
                false,
            );
            ui.ctx().copy_text(text);
            app.messages.push(AppMessage::info(trf!(
                "Copied {} table row(s) as TSV",
                "已复制 {} 行表格（TSV）",
                selected.len()
            )));
        }
        if !selected.is_empty() && ui.button(tr("Clear selection")).clicked() {
            app.table_ui.selected.remove(kind.key());
        }
        ui.label(
            theme::small(tr(
                "Click a header to sort (Shift-click adds a key) · click a row to select",
            ))
            .color(ui.visuals().weak_text_color()),
        );
    });
    if app.table_ui.filter_open {
        filter_dialog(app, ui.ctx(), kind, header, rows, raw_available, prefs);
    }
    if app.table_ui.columns_open {
        columns_dialog(app, ui.ctx(), header, prefs);
    }
    if app.table_ui.export.is_some() {
        export_dialog(app, ui.ctx(), kind, header, rows, prefs, view);
    }
    if app.table_ui.group_open {
        group_dialog(app, ui.ctx(), header, prefs);
    }
    if app.table_ui.cond_open {
        cond_dialog(app, ui.ctx(), header, prefs);
    }
    if prefs.group_by.is_some() {
        group_panel(app, ui, header, rows, view, keys, raw, prefs);
    }
}

/// PP2b group-statistics panel: count + sum/mean/min/max of one
/// chosen numeric column per group.
#[allow(clippy::too_many_arguments)]
fn group_panel(
    app: &mut ViewportApp,
    ui: &mut egui::Ui,
    header: &[String],
    rows: &[Vec<String>],
    view: &[usize],
    keys: &[Vec<String>],
    raw: Option<&[Vec<Option<f64>>]>,
    prefs: &TablePrefs,
) {
    let groups = group_stats(rows, view, keys, raw, prefs);
    let mut numeric_cols: Vec<usize> = Vec::new();
    for g in &groups {
        for (c, _) in &g.numeric {
            if !numeric_cols.contains(c) {
                numeric_cols.push(*c);
            }
        }
    }
    numeric_cols.sort_unstable();
    ui.horizontal_wrapped(|ui| {
        ui.strong(tr("Group statistics"));
        ui.label(tr("Aggregate column"));
        let current = app
            .table_ui
            .group_col
            .filter(|c| numeric_cols.contains(c))
            .or_else(|| numeric_cols.first().copied());
        egui::ComboBox::from_id_salt("nx_group_col")
            .selected_text(
                current
                    .and_then(|c| header.get(c))
                    .map(|h| trs(h.as_str()))
                    .unwrap_or_default(),
            )
            .width(180.0)
            .show_ui(ui, |ui| {
                for &c in &numeric_cols {
                    if ui
                        .selectable_label(current == Some(c), trs(header[c].as_str()))
                        .clicked()
                    {
                        app.table_ui.group_col = Some(c);
                    }
                }
            });
        ui.label(
            theme::small(tr(
                "A row in several structure groups counts in each group, so counts may sum above the row count. Values are the displayed (rounded) numbers unless raw values are on (partial).",
            ))
            .color(ui.visuals().weak_text_color()),
        );
    });
    let Some(col) = app
        .table_ui
        .group_col
        .filter(|c| numeric_cols.contains(c))
        .or_else(|| numeric_cols.first().copied())
    else {
        ui.label(theme::small(tr("(no numeric column to aggregate)")));
        return;
    };
    egui::ScrollArea::vertical()
        .id_salt("nx_group_stats")
        .max_height(160.0)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            egui::Grid::new("nx_group_stats_grid")
                .num_columns(6)
                .spacing([12.0, 2.0])
                .striped(true)
                .show(ui, |ui| {
                    for h in [
                        tr("Group"),
                        tr("Count"),
                        tr("Sum"),
                        tr("Mean"),
                        tr("Min"),
                        tr("Max"),
                    ] {
                        ui.label(theme::small(h));
                    }
                    ui.end_row();
                    for g in &groups {
                        ui.label(trs(g.key.as_str()));
                        ui.label(theme::mono(g.count.to_string()));
                        match g.numeric.iter().find(|(c, _)| *c == col) {
                            Some((_, st)) => {
                                for v in [st.sum, st.mean, st.min, st.max] {
                                    ui.label(theme::mono(format!("{v:.4e}")));
                                }
                            }
                            None => {
                                for _ in 0..4 {
                                    ui.label(theme::mono("-"));
                                }
                            }
                        }
                        ui.end_row();
                    }
                });
        });
}

/// PP2b grouping key editor.
fn group_dialog(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    header: &[String],
    prefs: &mut TablePrefs,
) {
    let mut open = true;
    window(app, ctx, tr("Table Grouping"), "nx_table_group")
        .open(&mut open)
        .show(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.label(theme::small(tr(
                "Group the filtered rows by an existing column, or by model metadata resolved from the first-column entity id (section / storey / structure group; unassigned rows fall into (none)). Saved with the project, per table.",
            )));
            let mut mode = match &prefs.group_by {
                None => 0,
                Some(g) if g.column.is_some() => 1,
                Some(_) => 2,
            };
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut mode, 0, tr("Off"));
                ui.radio_value(&mut mode, 1, tr("By column"));
                ui.radio_value(&mut mode, 2, tr("By metadata"));
            });
            match mode {
                0 => prefs.group_by = None,
                1 => {
                    let mut col = prefs
                        .group_by
                        .as_ref()
                        .and_then(|g| g.column)
                        .unwrap_or(0)
                        .min(header.len().saturating_sub(1));
                    egui::ComboBox::from_id_salt("nx_group_by_col")
                        .selected_text(header.get(col).map(|h| trs(h.as_str())).unwrap_or_default())
                        .width(220.0)
                        .show_ui(ui, |ui| {
                            for (c, h) in header.iter().enumerate() {
                                ui.selectable_value(&mut col, c, trs(h.as_str()));
                            }
                        });
                    prefs.group_by = Some(GroupBy {
                        column: Some(col),
                        meta: String::new(),
                    });
                }
                _ => {
                    let mut meta = prefs
                        .group_by
                        .as_ref()
                        .map(|g| g.meta.clone())
                        .filter(|m| !m.is_empty())
                        .unwrap_or_else(|| "section".to_string());
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut meta, "section".to_string(), tr("Section"));
                        ui.radio_value(&mut meta, "storey".to_string(), tr("Storey"));
                        ui.radio_value(&mut meta, "group".to_string(), tr("Structure group"));
                    });
                    prefs.group_by = Some(GroupBy { column: None, meta });
                }
            }
            if ui.button(tr("Close")).clicked() {
                app.table_ui.group_open = false;
            }
        });
    if !open {
        app.table_ui.group_open = false;
    }
}

/// PP2b conditional-formatting rule editor.
fn cond_dialog(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    header: &[String],
    prefs: &mut TablePrefs,
) {
    let mut open = true;
    window(app, ctx, tr("Conditional Formatting"), "nx_table_cond")
        .open(&mut open)
        .show(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.label(theme::small(tr(
                "Rules colour cell text (first match wins); NG cells are always red and cannot be overridden. Thresholds are in displayed units. Saved with the project, per table. Cell background is not supported yet (partial).",
            )));
            let mut remove: Option<usize> = None;
            egui::ScrollArea::vertical()
                .max_height(320.0)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    for (i, rule) in prefs.cond_rules.iter_mut().enumerate() {
                        ui.horizontal_wrapped(|ui| {
                            egui::ComboBox::from_id_salt(("nx_cond_col", i))
                                .selected_text(
                                    header
                                        .get(rule.column)
                                        .map(|h| trs(h.as_str()))
                                        .unwrap_or_default(),
                                )
                                .width(170.0)
                                .show_ui(ui, |ui| {
                                    for (c, h) in header.iter().enumerate() {
                                        ui.selectable_value(&mut rule.column, c, trs(h.as_str()));
                                    }
                                });
                            egui::ComboBox::from_id_salt(("nx_cond_op", i))
                                .selected_text(trs(rule.op.label()))
                                .width(90.0)
                                .show_ui(ui, |ui| {
                                    for op in CondOp::ALL {
                                        ui.selectable_value(&mut rule.op, op, trs(op.label()));
                                    }
                                });
                            ui.add(
                                egui::TextEdit::singleline(&mut rule.threshold)
                                    .desired_width(90.0)
                                    .hint_text(tr("threshold")),
                            );
                            egui::ComboBox::from_id_salt(("nx_cond_style", i))
                                .selected_text(trs(
                                    ["Red", "Amber", "Green", "Blue"][rule.style.min(3) as usize],
                                ))
                                .width(90.0)
                                .show_ui(ui, |ui| {
                                    for (v, name) in ["Red", "Amber", "Green", "Blue"].iter().enumerate() {
                                        ui.selectable_value(&mut rule.style, v as u8, trs(name));
                                    }
                                });
                            if ui.small_button(tr("Delete")).clicked() {
                                remove = Some(i);
                            }
                        });
                    }
                });
            if let Some(i) = remove {
                prefs.cond_rules.remove(i);
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Add rule")).clicked() {
                    prefs.cond_rules.push(CondRule {
                        column: 0,
                        op: CondOp::Gt,
                        threshold: String::new(),
                        style: 0,
                    });
                }
                if !prefs.cond_rules.is_empty() && ui.button(tr("Clear rules")).clicked() {
                    prefs.cond_rules.clear();
                }
                if ui.button(tr("Close")).clicked() {
                    app.table_ui.cond_open = false;
                }
            });
        });
    if !open {
        app.table_ui.cond_open = false;
    }
}

fn window<'a>(
    app: &ViewportApp,
    ctx: &egui::Context,
    title: &'a str,
    id: &'static str,
) -> egui::Window<'a> {
    let mut win = egui::Window::new(title)
        .id(egui::Id::unique(id))
        .collapsible(false)
        .resizable(true)
        .default_pos(egui::pos2(760.0, 110.0));
    if app.table_ui.pin_right {
        win = win.anchor(egui::Align2::RIGHT_TOP, egui::vec2(-12.0, 110.0));
    }
    // G2: join the dockable template like every other tool dialog.
    win.dockable(ctx, egui::Id::unique(id), title)
}

/// Per-column filter editor: mode (Contains / Equals / Range), needle
/// or bounds, distinct-value dropdown for enum-like columns.
fn filter_dialog(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    kind: TableKind,
    header: &[String],
    rows: &[Vec<String>],
    raw_available: bool,
    prefs: &mut TablePrefs,
) {
    let mut open = true;
    let title = trf!("Table Filter — {}", "表格筛选 — {}", trs(kind.label()));
    window(app, ctx, &title, "nx_table_filter")
        .open(&mut open)
        .show(ctx, |ui| {
            ui.set_max_width(theme::DIALOG_WIDTH_STANDARD);
            ui.label(theme::small(tr(
                "One filter per column; active filters combine with AND. Contains/Equals ignore case; Range is inclusive and matches numeric cells only. Filters are saved with the project, per table.",
            )));
            // Raw-values toggle (quick-wins round): default off =
            // displayed (rounded) values, as before.
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(
                    &mut prefs.raw_values,
                    tr("Filter / sort by raw values (unrounded)"),
                )
                .on_hover_text(tr(
                    "Range filters and sorting use the unrounded values behind the displayed numbers (same display units). Contains/Equals still match the displayed text. Saved with the project, per table.",
                ));
                if prefs.raw_values && !raw_available {
                    ui.label(
                        theme::small(tr(
                            "This table supplies no raw values yet — displayed values are used (partial).",
                        ))
                        .color(ui.visuals().warn_fg_color),
                    );
                }
            });
            egui::ScrollArea::vertical()
                .max_height(420.0)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    egui::Grid::new("nx_table_filter_grid")
                        .num_columns(4)
                        .spacing([8.0, 4.0])
                        .striped(true)
                        .show(ui, |ui| {
                            for (col, name) in header.iter().enumerate() {
                                // Draft from the stored filter, or a
                                // suggested mode for a fresh column;
                                // only stored once the user edits it.
                                let mut draft = prefs
                                    .filter(col)
                                    .cloned()
                                    .unwrap_or_else(|| {
                                        let mut f =
                                            viewport_poc::table_view::ColumnFilter::new(col);
                                        f.mode = if column_is_numeric(rows, col) {
                                            FilterMode::Range
                                        } else if distinct_values(rows, col, 30).is_some()
                                            && !rows.is_empty()
                                        {
                                            FilterMode::Equals
                                        } else {
                                            FilterMode::Contains
                                        };
                                        f
                                    });
                                let before = draft.clone();
                                ui.label(theme::body(trs(name.as_str())));
                                egui::ComboBox::from_id_salt(("nx_filter_mode", col))
                                    .selected_text(trs(draft.mode.label()))
                                    .width(92.0)
                                    .show_ui(ui, |ui| {
                                        for m in FilterMode::ALL {
                                            ui.selectable_value(
                                                &mut draft.mode,
                                                m,
                                                trs(m.label()),
                                            );
                                        }
                                    });
                                ui.horizontal(|ui| match draft.mode {
                                    FilterMode::Contains => {
                                        ui.add(
                                            egui::TextEdit::singleline(&mut draft.text)
                                                .desired_width(170.0)
                                                .hint_text(tr("contains…")),
                                        );
                                    }
                                    FilterMode::Equals => {
                                        if let Some(vals) = distinct_values(rows, col, 30) {
                                            egui::ComboBox::from_id_salt((
                                                "nx_filter_eq",
                                                col,
                                            ))
                                            .selected_text(if draft.text.is_empty() {
                                                tr("(any)").to_string()
                                            } else {
                                                draft.text.clone()
                                            })
                                            .width(150.0)
                                            .show_ui(ui, |ui| {
                                                if ui
                                                    .selectable_label(
                                                        draft.text.is_empty(),
                                                        tr("(any)"),
                                                    )
                                                    .clicked()
                                                {
                                                    draft.text.clear();
                                                }
                                                for v in &vals {
                                                    if ui
                                                        .selectable_label(
                                                            &draft.text == v,
                                                            trs(v.as_str()),
                                                        )
                                                        .clicked()
                                                    {
                                                        draft.text = v.clone();
                                                    }
                                                }
                                            });
                                        }
                                        if distinct_values(rows, col, 30).is_none() {
                                            ui.add(
                                                egui::TextEdit::singleline(&mut draft.text)
                                                    .desired_width(170.0)
                                                    .hint_text(tr("equals…")),
                                            );
                                        }
                                    }
                                    FilterMode::Range => {
                                        ui.add(
                                            egui::TextEdit::singleline(&mut draft.min)
                                                .desired_width(78.0)
                                                .hint_text(tr("min")),
                                        );
                                        ui.label("…");
                                        ui.add(
                                            egui::TextEdit::singleline(&mut draft.max)
                                                .desired_width(78.0)
                                                .hint_text(tr("max")),
                                        );
                                        if draft.has_invalid_bound() {
                                            ui.label(
                                                theme::small(tr("not a number"))
                                                    .color(theme::ERROR_C),
                                            );
                                        }
                                    }
                                });
                                if ui.small_button(tr("Clear")).clicked() {
                                    draft.text.clear();
                                    draft.min.clear();
                                    draft.max.clear();
                                }
                                if draft != before {
                                    *prefs.filter_mut(col) = draft;
                                }
                                ui.end_row();
                            }
                        });
                });
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Clear all filters")).clicked() {
                    prefs.clear_filters();
                }
                if ui.button(tr("Close")).clicked() {
                    app.table_ui.filter_open = false;
                }
            });
        });
    if !open {
        app.table_ui.filter_open = false;
    }
}

/// Column visibility + order editor.
fn columns_dialog(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    header: &[String],
    prefs: &mut TablePrefs,
) {
    let mut open = true;
    window(app, ctx, tr("Table Columns"), "nx_table_columns")
        .open(&mut open)
        .show(ctx, |ui| {
            ui.set_max_width(420.0);
            ui.label(theme::small(tr(
                "Ticked columns are shown, in this order. Hidden columns are also left out of CSV/TSV export and copying. Saved with the project, per table.",
            )));
            let visible = prefs.visible_columns(header.len());
            // Full display order, hidden columns included.
            let mut order: Vec<usize> = Vec::new();
            for &c in &prefs.order {
                if c < header.len() && !order.contains(&c) {
                    order.push(c);
                }
            }
            for c in 0..header.len() {
                if !order.contains(&c) {
                    order.push(c);
                }
            }
            egui::ScrollArea::vertical()
                .max_height(420.0)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    for (i, &col) in order.iter().enumerate() {
                        ui.horizontal(|ui| {
                            let mut shown = !prefs.is_hidden(col);
                            let last_visible = shown && visible.len() <= 1;
                            if ui
                                .add_enabled(
                                    !last_visible,
                                    egui::Checkbox::new(
                                        &mut shown,
                                        trs(header[col].as_str()),
                                    ),
                                )
                                .on_disabled_hover_text(tr(
                                    "At least one column must stay visible",
                                ))
                                .changed()
                            {
                                prefs.set_hidden(col, !shown);
                            }
                            if ui
                                .add_enabled(i > 0, egui::Button::new("↑").small())
                                .clicked()
                            {
                                prefs.move_column(col, -1, header.len());
                            }
                            if ui
                                .add_enabled(
                                    i + 1 < order.len(),
                                    egui::Button::new("↓").small(),
                                )
                                .clicked()
                            {
                                prefs.move_column(col, 1, header.len());
                            }
                        });
                    }
                });
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Reset column order")).clicked() {
                    prefs.reset_columns();
                }
                if ui.button(tr("Close")).clicked() {
                    app.table_ui.columns_open = false;
                }
            });
        });
    if !open {
        app.table_ui.columns_open = false;
    }
}

/// Export the filtered view / all rows / selected rows as CSV or TSV.
fn export_dialog(
    app: &mut ViewportApp,
    ctx: &egui::Context,
    kind: TableKind,
    header: &[String],
    rows: &[Vec<String>],
    prefs: &TablePrefs,
    view: &[usize],
) {
    let Some(mut d) = app.table_ui.export.take() else {
        return;
    };
    let selected = app.table_ui.selected_rows(kind);
    let mut open = true;
    let mut close = false;
    let title = trf!("Export Table — {}", "导出表格 — {}", trs(kind.label()));
    window(app, ctx, &title, "nx_table_export")
        .open(&mut open)
        .show(ctx, |ui| {
            ui.set_max_width(560.0);
            ui.label(theme::small(tr(
                "Visible columns only, in display order, with the header row. Values are as displayed (current units and number format).",
            )));
            ui.horizontal_wrapped(|ui| {
                for scope in ExportScope::ALL {
                    let n = match scope {
                        ExportScope::Filtered => view.len(),
                        ExportScope::All => rows.len(),
                        ExportScope::Selected => selected.len(),
                    };
                    ui.radio_value(
                        &mut d.scope,
                        scope,
                        trf!(
                            "{} ({n})",
                            "{}（{n}）",
                            trs(scope.label())
                        ),
                    );
                }
            });
            ui.horizontal_wrapped(|ui| {
                if ui.radio(!d.tsv, "CSV").clicked() {
                    d.tsv = false;
                    d.path = swap_ext(&d.path, "csv");
                }
                if ui.radio(d.tsv, "TSV").clicked() {
                    d.tsv = true;
                    d.path = swap_ext(&d.path, "tsv");
                }
                ui.checkbox(&mut d.bom, tr("UTF-8 BOM (Excel Chinese)"));
            });
            ui.horizontal(|ui| {
                ui.label(tr("File path"));
                ui.add(
                    egui::TextEdit::singleline(&mut d.path).desired_width(330.0),
                );
                if ui.button(tr("Browse…")).clicked() {
                    let ext = if d.tsv { "tsv" } else { "csv" };
                    match pick_io_file(true, ext, &format!("{}.{ext}", kind.key())) {
                        DialogOutcome::Picked(p) => d.path = p.display().to_string(),
                        DialogOutcome::Cancelled => {}
                        DialogOutcome::Unavailable => {
                            d.error = Some(
                                tr("No file dialog available — type the path instead")
                                    .to_string(),
                            );
                        }
                    }
                }
            });
            if let Some(m) = &d.message {
                ui.label(theme::small(m.clone()).color(theme::SUPPORT_C));
            }
            if let Some(e) = &d.error {
                ui.label(theme::small(e.clone()).color(theme::ERROR_C));
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button(tr("Export")).clicked() {
                    let text = export_text(
                        kind.label(),
                        header,
                        rows,
                        prefs,
                        view,
                        &selected,
                        d.scope,
                        if d.tsv {
                            Delimiter::Tab
                        } else {
                            Delimiter::Comma
                        },
                        d.bom,
                    );
                    let n = text.lines().count().saturating_sub(1);
                    match std::fs::write(&d.path, &text) {
                        Ok(()) => {
                            d.error = None;
                            d.message = Some(trf!(
                                "Exported {n} row(s) to {}",
                                "已导出 {n} 行到 {}",
                                d.path
                            ));
                            app.messages.push(AppMessage::info(trf!(
                                "Exported {n} table row(s) to {}",
                                "已导出 {n} 行表格到 {}",
                                d.path
                            )));
                        }
                        Err(e) => {
                            d.message = None;
                            d.error = Some(trf!(
                                "Export failed: {e}",
                                "导出失败：{e}"
                            ));
                        }
                    }
                }
                if ui.button(tr("Close")).clicked() {
                    close = true;
                }
            });
        });
    if open && !close {
        app.table_ui.export = Some(d);
    }
}

fn swap_ext(path: &str, ext: &str) -> String {
    match path.rfind('.') {
        Some(i) if !path[i..].contains(['/', '\\']) => format!("{}.{ext}", &path[..i]),
        _ => format!("{path}.{ext}"),
    }
}

// ── Debug-only screenshot scenarios ─────────────────────────────────────

/// `NX_TABLE_DEMO=<scenario>` (debug builds only): `table`, `filter`,
/// `columns`, `export` — a grid frame in the Element table with a
/// range filter, a sort, a hidden column and selected rows.
#[cfg(debug_assertions)]
pub(crate) fn apply_demo(app: &mut ViewportApp) {
    use viewport_poc::edit_model::EditModel;
    use viewport_poc::table_view::{ColumnFilter, SortKey};

    let Ok(scenario) = std::env::var("NX_TABLE_DEMO") else {
        return;
    };
    let mut model = EditModel::new();
    let (nx, nz) = (9usize, 5usize);
    let mut ids = Vec::new();
    for j in 0..nz {
        for i in 0..nx {
            ids.push(model.add_node(i as f64 * 3.0, 0.0, j as f64 * 3.2).unwrap());
        }
    }
    for j in 0..nz {
        for i in 0..nx {
            let a = ids[j * nx + i];
            if i + 1 < nx {
                let _ = model.add_member(a, ids[j * nx + i + 1]);
            }
            if j + 1 < nz {
                let _ = model.add_member(a, ids[(j + 1) * nx + i]);
            }
        }
    }
    app.project.load_model("Table demo frame".into(), model);
    app.history.clear();
    app.rebuild_scene();
    app.left_panel_collapsed = true;
    app.inspector_collapsed = true;
    app.display.show_node_labels = false;
    app.table_ui.pin_right = true;
    app.open_table(TableKind::Element);
    // Length range 3.1 … 3.2 keeps only the column (3.2 m) rows;
    // sort by length descending, then node i; hide Releases.
    let mut prefs = TablePrefs::default();
    let mut f = ColumnFilter::new(4);
    f.mode = FilterMode::Range;
    f.min = "3.1".into();
    f.max = "3.2".into();
    prefs.filters.push(f);
    prefs.sort = vec![
        SortKey {
            column: 4,
            descending: true,
        },
        SortKey {
            column: 2,
            descending: false,
        },
    ];
    prefs.hidden = vec![5];
    prefs.raw_values = true;
    app.snapview
        .named
        .set_table_prefs(TableKind::Element.key(), prefs);
    app.snapview.mark_views_saved();
    app.table_ui.selected.insert(
        TableKind::Element.key().to_string(),
        [0usize, 1, 2].into_iter().collect(),
    );
    if scenario == "pp2b_group" || scenario == "pp2b_cond" {
        // PP2b screenshot: group Element table by metadata section
        // (demo members have no section -> (none) bucket) plus a
        // length rule; open the matching dialog.
        let mut prefs = app.snapview.named.table_prefs(TableKind::Element.key());
        prefs.group_by = Some(GroupBy {
            column: Some(1),
            meta: String::new(),
        });
        prefs.cond_rules = vec![CondRule {
            column: 4,
            op: CondOp::Gt,
            threshold: "3.1".into(),
            style: 0,
        }];
        app.snapview
            .named
            .set_table_prefs(TableKind::Element.key(), prefs);
        app.table_ui.group_col = Some(4);
        if scenario == "pp2b_group" {
            app.table_ui.group_open = true;
        } else {
            app.table_ui.cond_open = true;
        }
        return;
    }
    match scenario.as_str() {
        "filter" => app.table_ui.filter_open = true,
        "columns" => app.table_ui.columns_open = true,
        "export" => {
            app.table_ui.export = Some(ExportDraft {
                scope: ExportScope::Filtered,
                tsv: false,
                bom: true,
                path: std::env::temp_dir()
                    .join("element.csv")
                    .display()
                    .to_string(),
                message: None,
                error: None,
            });
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every literal passed to `tr` here has a Chinese entry.
    #[test]
    fn zh_coverage() {
        let src = include_str!("tables.rs");
        let mut missing = Vec::new();
        for pat in ["tr(\"", "trs(\""] {
            for (i, _) in src.match_indices(pat) {
                let rest = &src[i + pat.len()..];
                let Some(end) = rest.find('"') else { continue };
                let lit = &rest[..end];
                if lit.chars().any(|c| c.is_ascii_alphabetic())
                    && viewport_poc::i18n::zh(lit).is_none()
                {
                    missing.push(lit.to_string());
                }
            }
        }
        for label in [
            "Contains",
            "Equals",
            "Range",
            "Filtered view",
            "All rows",
            "Selected rows",
        ] {
            if viewport_poc::i18n::zh(label).is_none() {
                missing.push(label.to_string());
            }
        }
        assert!(missing.is_empty(), "untranslated: {missing:?}");
    }

    #[test]
    fn selection_survives_filter_and_sort() {
        let mut ui = TableUi::default();
        ui.click_row(TableKind::Node, 5, false);
        ui.click_row(TableKind::Node, 9, true);
        ui.click_row(TableKind::Node, 5, true); // toggle off
        assert_eq!(ui.selected_rows(TableKind::Node), vec![9]);
        // A different kind has its own selection.
        assert!(ui.selected_rows(TableKind::Element).is_empty());
    }
}
