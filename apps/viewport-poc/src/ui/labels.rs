//! Viewport label layer (GUI optimisation round, render quality).
//!
//! 3-D labels (node / element IDs, force / stress values, cable forces,
//! lane names, tendon names, PSC ratios) are queued with [`text`] during the
//! frame and laid out once by [`flush`]: sorted by priority, each label tries
//! a few offsets (as anchored, above, below, right, left) and is placed at
//! the first one that does not overlap an already placed label — otherwise it
//! is culled.  Placed labels get a translucent background plate so they stay
//! readable over geometry.  With *Label plates* off, [`text`] draws
//! immediately exactly as before.

use std::cell::RefCell;

use egui::{Align2, Color32, FontId, Pos2, Rect, Vec2};

/// Priorities (higher wins a contested spot).
pub const PRIO_ID: i32 = 1;
pub const PRIO_VALUE: i32 = 2;
pub const PRIO_NAME: i32 = 3;
pub const PRIO_LANE: i32 = 4;

struct Queued {
    pos: Pos2,
    align: Align2,
    text: String,
    font: FontId,
    color: Color32,
    prio: i32,
}

thread_local! {
    static QUEUE: RefCell<Vec<Queued>> = const { RefCell::new(Vec::new()) };
}

/// Queue (or, with plates off, draw) one viewport label.
pub fn text(
    painter: &egui::Painter,
    pos: Pos2,
    align: Align2,
    text: impl ToString,
    font: FontId,
    color: Color32,
    prio: i32,
) {
    if !viewport_poc::display::quality().label_plates {
        painter.text(pos, align, text.to_string(), font, color);
        return;
    }
    QUEUE.with(|q| {
        let mut q = q.borrow_mut();
        q.push(Queued {
            pos,
            align,
            text: text.to_string(),
            font,
            color,
            prio,
        });
    });
}

/// Candidate placements for a label of `size` anchored at `pos`.
fn candidates(pos: Pos2, align: Align2, size: Vec2) -> [Rect; 5] {
    let base = align.anchor_size(pos, size);
    // Gaps leave room for both rects' 2-px padding.
    let dy = size.y + 6.0;
    let dx = size.x + 6.0;
    [
        base,
        base.translate(Vec2::new(0.0, -dy)),
        base.translate(Vec2::new(0.0, dy)),
        base.translate(Vec2::new(dx, 0.0)),
        base.translate(Vec2::new(-dx, 0.0)),
    ]
}

/// Side of the spatial-hash cells used by [`place`] (px).
const CELL: f32 = 32.0;

/// Cell range covered by `r`.
fn cells(r: Rect) -> (i32, i32, i32, i32) {
    (
        (r.min.x / CELL).floor() as i32,
        (r.min.y / CELL).floor() as i32,
        (r.max.x / CELL).floor() as i32,
        (r.max.y / CELL).floor() as i32,
    )
}

/// Greedy placement: returns the chosen rect per input (None = culled).
///
/// Placed rects are bucketed in a uniform grid, so each overlap test only
/// looks at nearby labels (dense views with thousands of node labels used
/// to be quadratic here).
pub fn place(items: &[(Pos2, Align2, Vec2, i32)], clip: Rect) -> Vec<Option<Rect>> {
    let mut idx: Vec<usize> = (0..items.len()).collect();
    idx.sort_by_key(|&i| (-items[i].3, i));
    let mut placed: Vec<Rect> = Vec::new();
    let mut grid: std::collections::HashMap<(i32, i32), Vec<u32>> = std::collections::HashMap::new();
    let mut out = vec![None; items.len()];
    for i in idx {
        let (pos, align, size, _) = items[i];
        for r in candidates(pos, align, size) {
            if !clip.contains_rect(r) {
                continue;
            }
            let padded = r.expand(2.0);
            let (x0, y0, x1, y1) = cells(padded);
            let hit = (y0..=y1).any(|cy| {
                (x0..=x1).any(|cx| {
                    grid.get(&(cx, cy))
                        .is_some_and(|v| v.iter().any(|&k| placed[k as usize].intersects(padded)))
                })
            });
            if !hit {
                let k = placed.len() as u32;
                placed.push(padded);
                for cy in y0..=y1 {
                    for cx in x0..=x1 {
                        grid.entry((cx, cy)).or_default().push(k);
                    }
                }
                out[i] = Some(r);
                break;
            }
        }
    }
    out
}

/// Lay out and draw the queued labels (call once per frame after all
/// overlays).  `plate` is the background colour.
pub fn flush(painter: &egui::Painter, plate: Color32, border: Color32) {
    let mut queued: Vec<Queued> = QUEUE.with(|q| std::mem::take(&mut *q.borrow_mut()));
    // Labels anchored far outside the view can never be placed (every
    // candidate must lie inside the clip rect): skip their text layout.
    let reach = painter.clip_rect().expand(240.0);
    queued.retain(|l| reach.contains(l.pos));
    if queued.is_empty() {
        return;
    }
    let galleys: Vec<_> = queued
        .iter()
        .map(|l| painter.layout_no_wrap(l.text.clone(), l.font.clone(), l.color))
        .collect();
    let items: Vec<(Pos2, Align2, Vec2, i32)> = queued
        .iter()
        .zip(&galleys)
        .map(|(l, g)| (l.pos, l.align, g.size(), l.prio))
        .collect();
    let rects = place(&items, painter.clip_rect());
    for ((l, g), r) in queued.iter().zip(galleys).zip(rects) {
        let Some(r) = r else { continue };
        let pr = r.expand2(Vec2::new(3.0, 1.5));
        painter.rect_filled(pr, 3.0, plate);
        painter.rect_stroke(pr, 3.0, egui::Stroke::new(1.0_f32, border), egui::StrokeKind::Inside);
        painter.galley(r.min, g, l.color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overlapping_labels_are_offset_or_culled_by_priority() {
        let clip = Rect::from_min_size(Pos2::ZERO, Vec2::new(400.0, 300.0));
        let s = Vec2::new(40.0, 12.0);
        let p = Pos2::new(200.0, 150.0);
        let items = vec![
            (p, Align2::CENTER_CENTER, s, PRIO_ID),
            (p, Align2::CENTER_CENTER, s, PRIO_LANE),
            (p, Align2::CENTER_CENTER, s, PRIO_VALUE),
        ];
        let r = place(&items, clip);
        // The lane label (highest priority) keeps the anchored spot.
        assert_eq!(r[1], Some(Align2::CENTER_CENTER.anchor_size(p, s)));
        // The others moved to free spots; nothing overlaps.
        let placed: Vec<Rect> = r.iter().flatten().copied().collect();
        assert_eq!(placed.len(), 3);
        for (i, a) in placed.iter().enumerate() {
            for b in &placed[i + 1..] {
                assert!(!a.intersects(*b), "{a:?} overlaps {b:?}");
            }
        }
        // Six labels at one point: only five candidate spots → one is culled.
        let many = vec![(p, Align2::CENTER_CENTER, s, PRIO_ID); 6];
        assert_eq!(place(&many, clip).iter().filter(|r| r.is_some()).count(), 5);
    }
}
