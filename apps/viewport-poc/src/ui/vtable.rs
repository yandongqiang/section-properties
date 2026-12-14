//! Virtualised tables (GUI optimisation round, item 3).
//!
//! Thin wrapper over `egui_extras::TableBuilder` whose body uses
//! `TableBody::rows`, so only the rows inside the visible scroll window are
//! laid out and painted — a 5 000-row node / element / result table costs
//! about as much per frame as one screenful.  The header stays pinned while
//! the body scrolls.
//!
//! Tail round G adds [`show_ex`]: clickable headers (sort, Shift-click
//! for a secondary key), sort marks (`▲1` / `▼2`) and selected-row
//! highlighting.  Filtering / sorting themselves happen on row indices
//! in `structural_model::table_view`, never on widgets.

use std::hash::Hash;

use egui_extras::{Column, TableBuilder};
use viewport_poc::i18n::tr;
use viewport_poc::i18n::trs;

/// Draw a virtualised, striped, column-resizable table filling the rest of
/// `ui`.  `cell(ui, row, col)` is only called for visible rows.
#[allow(dead_code)] // plain variant kept for simple tables / tests
pub fn show(
    ui: &mut egui::Ui,
    id_salt: impl Hash + std::fmt::Debug,
    header: &[String],
    n_rows: usize,
    cell: impl FnMut(&mut egui::Ui, usize, usize),
) {
    let mut no_click = None;
    show_ex(
        ui,
        id_salt,
        header,
        n_rows,
        &[],
        &|_| false,
        &mut no_click,
        cell,
    );
}

/// [`show`] with sort marks, header clicks and row selection.
///
/// * `sort_marks[col]` = `(priority, descending)` for display column
///   `col` (shorter than `header` = no marks on the rest);
/// * a header click is reported through `header_click` as
///   `(display column, shift held)` — the caller maps it to the
///   original column and cycles the sort;
/// * `selected(row)` highlights the row.
#[allow(clippy::too_many_arguments)]
pub fn show_ex(
    ui: &mut egui::Ui,
    id_salt: impl Hash + std::fmt::Debug,
    header: &[String],
    n_rows: usize,
    sort_marks: &[Option<(usize, bool)>],
    selected: &dyn Fn(usize) -> bool,
    header_click: &mut Option<(usize, bool)>,
    mut cell: impl FnMut(&mut egui::Ui, usize, usize),
) {
    let row_h = ui
        .text_style_height(&egui::TextStyle::Monospace)
        .max(ui.spacing().interact_size.y)
        + 2.0;
    let mut tb = TableBuilder::new(ui)
        .id_salt(id_salt)
        .striped(true)
        .resizable(true)
        .auto_shrink([false, false])
        .cell_layout(egui::Layout::left_to_right(egui::Align::Center));
    for (i, _) in header.iter().enumerate() {
        tb = if i + 1 == header.len() {
            tb.column(Column::remainder().at_least(30.0))
        } else {
            tb.column(Column::auto().at_least(40.0).clip(true))
        };
    }
    let mut clicked: Option<(usize, bool)> = None;
    tb.header(row_h, |mut h| {
        for (c, t) in header.iter().enumerate() {
            h.col(|ui| {
                let mark = sort_marks.get(c).copied().flatten();
                let label = match mark {
                    Some((prio, false)) => format!("{} \u{25b2}{prio}", trs(t.as_str())),
                    Some((prio, true)) => format!("{} \u{25bc}{prio}", trs(t.as_str())),
                    None => trs(t.as_str()).to_string(),
                };
                if t.is_empty() {
                    ui.strong(label);
                    return;
                }
                let resp = ui
                    .add(egui::Label::new(egui::RichText::new(label).strong()).sense(egui::Sense::click()))
                    .on_hover_text(tr(
                        "Click to sort · Shift-click adds a sort key · click again to reverse / clear",
                    ));
                if resp.clicked() {
                    clicked = Some((c, ui.input(|i| i.modifiers.shift)));
                }
            });
        }
    })
    .body(|body| {
        body.rows(row_h, n_rows, |mut row| {
            let r = row.index();
            row.set_selected(selected(r));
            for c in 0..header.len() {
                row.col(|ui| cell(ui, r, c));
            }
        });
    });
    if clicked.is_some() {
        *header_click = clicked;
    }
}

#[cfg(test)]
mod tests {
    /// 5 000 rows in a 600-pt-high table: only a screenful of cells is drawn.
    #[test]
    fn only_visible_rows_are_laid_out() {
        let ctx = egui::Context::default();
        let header: Vec<String> = ["A", "B", "C"].iter().map(|s| s.to_string()).collect();
        let mut calls = 0usize;
        let mut max_row = 0usize;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(800.0, 600.0),
            )),
            ..Default::default()
        };
        crate::ui::discard_output(ctx.run_ui(input, |root| {
            egui::CentralPanel::default().show(root, |ui| {
                super::show(ui, "vt_test", &header, 5000, |ui, r, _c| {
                    calls += 1;
                    max_row = max_row.max(r);
                    ui.label(format!("{r}"));
                });
            });
        }));
        assert!(calls > 0);
        assert!(calls < 3 * 60, "{calls} cells drawn for 5000 rows");
        assert!(max_row < 60, "last drawn row {max_row}");
    }
}
