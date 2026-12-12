//! Virtualised tables (GUI optimisation round, item 3).
//!
//! Thin wrapper over `egui_extras::TableBuilder` whose body uses
//! `TableBody::rows`, so only the rows inside the visible scroll window are
//! laid out and painted — a 5 000-row node / element / result table costs
//! about as much per frame as one screenful.  The header stays pinned while
//! the body scrolls.

use std::hash::Hash;

use egui_extras::{Column, TableBuilder};
use viewport_poc::i18n::trs;

/// Draw a virtualised, striped, column-resizable table filling the rest of
/// `ui`.  `cell(ui, row, col)` is only called for visible rows.
pub fn show(
    ui: &mut egui::Ui,
    id_salt: impl Hash + std::fmt::Debug,
    header: &[String],
    n_rows: usize,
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
    tb.header(row_h, |mut h| {
        for t in header {
            h.col(|ui| {
                ui.strong(trs(t.as_str()));
            });
        }
    })
    .body(|body| {
        body.rows(row_h, n_rows, |mut row| {
            let r = row.index();
            for c in 0..header.len() {
                row.col(|ui| cell(ui, r, c));
            }
        });
    });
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
