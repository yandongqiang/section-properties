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
use std::collections::HashMap;
use std::sync::Arc;

use egui::{Align2, Color32, FontId, Galley, Pos2, Rect, Vec2};

/// Priorities (higher wins a contested spot).
pub const PRIO_ID: i32 = 1;
pub const PRIO_VALUE: i32 = 2;
pub const PRIO_NAME: i32 = 3;
pub const PRIO_LANE: i32 = 4;

struct Queued {
    pos: Pos2,
    align: Align2,
    text: Arc<str>,
    size: f32,
    color: Color32,
    prio: i32,
}

/// Small multiplicative hasher (FxHash-style) for the per-frame label keys:
/// thousands of short strings per frame, no DoS concern.
#[derive(Default, Clone, Copy)]
struct Fx(u64);

impl std::hash::Hasher for Fx {
    fn write(&mut self, bytes: &[u8]) {
        let (words, rest) = bytes.as_chunks::<8>();
        for w in words {
            self.write_u64(u64::from_le_bytes(*w));
        }
        if !rest.is_empty() {
            let mut b = [0u8; 8];
            b[..rest.len()].copy_from_slice(rest);
            self.write_u64(u64::from_le_bytes(b) ^ ((rest.len() as u64) << 56));
        }
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_u32(&mut self, v: u32) {
        self.write_u64(v as u64);
    }
    fn write_u8(&mut self, v: u8) {
        self.write_u64(v as u64);
    }
    fn write_usize(&mut self, v: usize) {
        self.write_u64(v as u64);
    }
    fn write_i32(&mut self, v: i32) {
        self.write_u64(v as u32 as u64);
    }
    fn finish(&self) -> u64 {
        self.0
    }
}

type FxBuild = std::hash::BuildHasherDefault<Fx>;

/// Cross-frame state (polish round, item 4).
///
/// * `galleys`: laid-out text per (text, font size, colour) — a label's
///   galley only depends on those, so orbiting the camera never re-lays
///   out the thousands of `N…` / `M…` IDs.  Cleared when the DPI scale
///   changes or the map grows past a cap.
/// * `last_key` / `last`: the previous frame's placement; reused as-is when
///   the queued labels and the clip rect are bit-identical (static camera,
///   repaint from a hover or a dialog), so a still view costs ~nothing.
#[derive(Default)]
struct Cache {
    ppp: f32,
    galleys: HashMap<(Arc<str>, u32, Color32), Arc<Galley>, FxBuild>,
    last_key: Option<u64>,
    last: Vec<(Rect, Arc<Galley>, Color32)>,
    /// Diagnostics / tests.
    layouts: u64,
    placements: u64,
}

thread_local! {
    static QUEUE: RefCell<Vec<Queued>> = const { RefCell::new(Vec::new()) };
    static CACHE: RefCell<Option<Cache>> = const { RefCell::new(None) };
}

/// Galley-cache cap (entries) before it is dropped and rebuilt.
const GALLEY_CAP: usize = 40_000;

/// Margin (px) around the clip rect within which an anchor may still yield
/// a placeable label (the farthest candidate offset is one label size).
pub const REACH: f32 = 240.0;

/// Queue (or, with plates off, draw) one viewport label.
pub fn text(
    painter: &egui::Painter,
    pos: Pos2,
    align: Align2,
    text: impl Into<Arc<str>>,
    font: FontId,
    color: Color32,
    prio: i32,
) {
    let text: Arc<str> = text.into();
    if !viewport_poc::display::quality().label_plates {
        painter.text(pos, align, &*text, font, color);
        return;
    }
    QUEUE.with(|q| {
        q.borrow_mut().push(Queued {
            pos,
            align,
            text,
            size: font.size,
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

/// Greedy placement: returns the chosen rect per input (None = culled).
///
/// Placed rects are bucketed in a flat uniform grid over the clip rect, so
/// each overlap test only looks at nearby labels (dense views with
/// thousands of node labels used to be quadratic here).
pub fn place(items: &[(Pos2, Align2, Vec2, i32)], clip: Rect) -> Vec<Option<Rect>> {
    let mut idx: Vec<usize> = (0..items.len()).collect();
    idx.sort_by_key(|&i| (-items[i].3, i));
    // Grid over the clip rect (+ the 2-px padding).
    let origin = clip.min - Vec2::splat(4.0);
    let nx = ((clip.width() + 8.0) / CELL).ceil().max(1.0) as i32;
    let ny = ((clip.height() + 8.0) / CELL).ceil().max(1.0) as i32;
    let cell = |x: f32, y: f32| {
        (
            (((x - origin.x) / CELL).floor() as i32).clamp(0, nx - 1),
            (((y - origin.y) / CELL).floor() as i32).clamp(0, ny - 1),
        )
    };
    let mut grid: Vec<Vec<u32>> = vec![Vec::new(); (nx * ny) as usize];
    let mut placed: Vec<Rect> = Vec::new();
    let mut out = vec![None; items.len()];
    for i in idx {
        let (pos, align, size, _) = items[i];
        for r in candidates(pos, align, size) {
            if !clip.contains_rect(r) {
                continue;
            }
            let padded = r.expand(2.0);
            let (x0, y0) = cell(padded.min.x, padded.min.y);
            let (x1, y1) = cell(padded.max.x, padded.max.y);
            let hit = (y0..=y1).any(|cy| {
                (x0..=x1).any(|cx| {
                    grid[(cy * nx + cx) as usize]
                        .iter()
                        .any(|&k| placed[k as usize].intersects(padded))
                })
            });
            if !hit {
                let k = placed.len() as u32;
                placed.push(padded);
                for cy in y0..=y1 {
                    for cx in x0..=x1 {
                        grid[(cy * nx + cx) as usize].push(k);
                    }
                }
                out[i] = Some(r);
                break;
            }
        }
    }
    out
}

/// Bit-exact key of a frame's queued labels + clip rect.
fn frame_key(queued: &[Queued], clip: Rect, ppp: f32) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = Fx::default();
    for v in [clip.min.x, clip.min.y, clip.max.x, clip.max.y, ppp] {
        v.to_bits().hash(&mut h);
    }
    queued.len().hash(&mut h);
    for l in queued {
        l.pos.x.to_bits().hash(&mut h);
        l.pos.y.to_bits().hash(&mut h);
        (l.align.x() as u8, l.align.y() as u8).hash(&mut h);
        l.text.hash(&mut h);
        l.size.to_bits().hash(&mut h);
        l.color.hash(&mut h);
        l.prio.hash(&mut h);
    }
    h.finish()
}

/// Lay out and draw the queued labels (call once per frame after all
/// overlays).  `plate` is the background colour.
pub fn flush(painter: &egui::Painter, plate: Color32, border: Color32) {
    let mut queued: Vec<Queued> = QUEUE.with(|q| std::mem::take(&mut *q.borrow_mut()));
    // Labels anchored far outside the view can never be placed (every
    // candidate must lie inside the clip rect): skip them.
    let clip = painter.clip_rect();
    let reach = clip.expand(REACH);
    queued.retain(|l| reach.contains(l.pos));
    let ppp = painter.ctx().pixels_per_point();
    CACHE.with(|c| {
        let mut c = c.borrow_mut();
        let c = c.get_or_insert_with(Cache::default);
        if c.ppp != ppp || c.galleys.len() > GALLEY_CAP {
            c.galleys.clear();
            c.last_key = None;
            c.ppp = ppp;
        }
        let key = frame_key(&queued, clip, ppp);
        if c.last_key != Some(key) {
            // Galleys (cached across frames), then placement.
            let galleys: Vec<Arc<Galley>> = queued
                .iter()
                .map(|l| {
                    let k = (l.text.clone(), l.size.to_bits(), l.color);
                    if let Some(g) = c.galleys.get(&k) {
                        return g.clone();
                    }
                    c.layouts += 1;
                    let g = painter.layout_no_wrap(
                        l.text.to_string(),
                        FontId::proportional(l.size),
                        l.color,
                    );
                    c.galleys.insert(k, g.clone());
                    g
                })
                .collect();
            let items: Vec<(Pos2, Align2, Vec2, i32)> = queued
                .iter()
                .zip(&galleys)
                .map(|(l, g)| (l.pos, l.align, g.size(), l.prio))
                .collect();
            let rects = place(&items, clip);
            c.placements += 1;
            c.last = queued
                .iter()
                .zip(galleys)
                .zip(rects)
                .filter_map(|((l, g), r)| r.map(|r| (r, g, l.color)))
                .collect();
            c.last_key = Some(key);
        }
        for (r, g, color) in &c.last {
            let pr = r.expand2(Vec2::new(3.0, 1.5));
            painter.rect_filled(pr, 3.0, plate);
            painter.rect_stroke(
                pr,
                3.0,
                egui::Stroke::new(1.0_f32, border),
                egui::StrokeKind::Inside,
            );
            painter.galley(r.min, g.clone(), *color);
        }
    });
}

/// `(text layouts, placements)` performed so far on this thread (tests).
#[cfg(test)]
fn counters() -> (u64, u64) {
    CACHE.with(|c| {
        c.borrow()
            .as_ref()
            .map_or((0, 0), |c| (c.layouts, c.placements))
    })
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

    /// Polish round, item 4: a still frame reuses the previous placement,
    /// a moved camera re-places but never re-lays out known label text.
    #[test]
    fn label_layout_is_cached_across_frames() {
        let ctx = egui::Context::default();
        let run = |shift: f32| {
            let input = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(800.0, 600.0))),
                ..Default::default()
            };
            crate::ui::discard_output(ctx.run_ui(input, |root| {
                let painter = root.painter().clone();
                for i in 0..400 {
                    let p = Pos2::new(
                        20.0 + (i % 20) as f32 * 38.0 + shift,
                        20.0 + (i / 20) as f32 * 28.0,
                    );
                    text(
                        &painter,
                        p,
                        Align2::LEFT_CENTER,
                        format!("N{i}"),
                        FontId::proportional(10.0),
                        Color32::WHITE,
                        PRIO_ID,
                    );
                }
                // Far off-screen: dropped before any layout.
                text(
                    &painter,
                    Pos2::new(-5000.0, 0.0),
                    Align2::LEFT_CENTER,
                    "far",
                    FontId::proportional(10.0),
                    Color32::WHITE,
                    PRIO_ID,
                );
                flush(&painter, Color32::BLACK, Color32::GRAY);
            }));
        };
        let (l0, p0) = counters();
        run(0.0);
        let (l1, p1) = counters();
        assert_eq!(
            (l1 - l0, p1 - p0),
            (400, 1),
            "first frame lays out every label once"
        );
        run(0.0);
        run(0.0);
        assert_eq!(counters(), (l1, p1), "still frames reuse the placement");
        run(3.0);
        let (l2, p2) = counters();
        assert_eq!(
            (l2 - l1, p2 - p1),
            (0, 1),
            "moved labels: re-placed, no new layout"
        );
    }
}
