//! Member internal-force diagram overlay (N / V / M), MIDAS/Abaqus style.
//!
//! For the selected member — or every member, per the *all members* toggle —
//! the sampled axial (N), shear (Vy / Vz) and bending-moment (Mz / My)
//! diagrams are drawn as polylines offset perpendicular to the member, with
//! the member axis as a baseline, faint hatching back to the baseline,
//! peak-value labels and a scale legend.
//!
//! Values come from
//! [`ViewportScene::member_section_forces`](viewport_poc::scene::ViewportScene::member_section_forces),
//! which recovers them from statics of the member's end forces plus its
//! distributed / point loads.  Offsets are along the member's **local**
//! `y` axis (N, Vy, Mz) or `z` axis (Vz, My); see [`SectionForces3D`] for the
//! sign convention.  Units are SI (N, N·m).
//!
//! # Envelope mode
//!
//! When the displayed result is an envelope the scene's diagram set carries its
//! retained sources (`MemberLoadSet::envelope`).  Both bounds are then sampled
//! **per position** with
//! [`envelope_diagram`](viewport_poc::scene::envelope_diagram):
//! `upper(x) = max_k f_k(x)`, `lower(x) = min_k f_k(x)`.  The `max` bound uses
//! the component colour and the usual width; the `min` bound is dimmer and
//! thinner, and the legend/peak labels say `max` / `min`.  Drawing the whole
//! curve of the source that governs at an end would be *below* the true
//! envelope mid-span, so it is never done.
//!
//! # Painter vs. GPU
//!
//! [`compute`] turns the samples into world-space line segments + label
//! anchors.  The Software renderer ([`show_diagrams`]) projects and paints
//! them; the GPU renderer consumes the same segments as depth-tested 3-D line
//! strips and only [`show_diagram_labels`] (labels + legend) stays on the
//! painter.  Both paths therefore agree exactly.

use egui;

use structural_analysis::FrameAnalysisResult3D;
use viewport_poc::camera::Camera3D;
use viewport_poc::display::{ResultDisplayState, fmt_eng};
use viewport_poc::scene::{
    DiagramComponent, SectionForces3D, ViewportScene, envelope_diagram,
};
use viewport_poc::selection::SelectionState;

use super::theme::ViewportPalette;
use crate::ViewportApp;

/// Samples per member along its length.
const SAMPLES: usize = 21;
/// Draw a hatch line back to the baseline every `HATCH_STEP` samples.
const HATCH_STEP: usize = 2;
/// Fraction of the member length used as the on-screen amplitude at peak.
const AMP_FRACTION: f64 = 0.30;

/// Polyline / hatching stroke width (px) — mirror of the painter values.
const POLYLINE_W: f32 = 2.0;
/// The `min` bound of an envelope is drawn thinner than the `max` bound.
const LOWER_POLYLINE_W: f32 = 1.25;
const HATCH_W: f32 = 1.0;
const BASELINE_W: f32 = 1.0;

const C_AXIAL: egui::Color32 = egui::Color32::from_rgb(120, 230, 120);
const C_SHEAR_Y: egui::Color32 = egui::Color32::from_rgb(255, 150, 60);
const C_SHEAR_Z: egui::Color32 = egui::Color32::from_rgb(255, 215, 130);
const C_MOMENT_Z: egui::Color32 = egui::Color32::from_rgb(90, 150, 255);
const C_MOMENT_Y: egui::Color32 = egui::Color32::from_rgb(160, 205, 255);
const C_BASELINE: egui::Color32 = egui::Color32::from_rgb(120, 120, 130);
// The legend box fill / text follow the active theme via `ViewportPalette`
// (`legend_bg` / `legend_border` / `label`), so the legend reads correctly on
// both the dark and the light canvas.  The per-component curve colours above
// are saturated mid-tones that stay legible on either background.

/// One selectable internal-force component.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Comp {
    N,
    Vy,
    Vz,
    Mz,
    My,
}

impl Comp {
    fn value(self, f: &SectionForces3D) -> f64 {
        match self {
            Comp::N => f.n,
            Comp::Vy => f.vy,
            Comp::Vz => f.vz,
            Comp::Mz => f.mz,
            Comp::My => f.my,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Comp::N => "N",
            Comp::Vy => "Vy",
            Comp::Vz => "Vz",
            Comp::Mz => "Mz",
            Comp::My => "My",
        }
    }

    fn color(self) -> egui::Color32 {
        match self {
            Comp::N => C_AXIAL,
            Comp::Vy => C_SHEAR_Y,
            Comp::Vz => C_SHEAR_Z,
            Comp::Mz => C_MOMENT_Z,
            Comp::My => C_MOMENT_Y,
        }
    }

    /// RGB triple of the component colour.
    fn rgb(self) -> [u8; 3] {
        let c = self.color();
        [c.r(), c.g(), c.b()]
    }

    /// `1` = offset along local `+y`, `2` = along local `+z`.
    fn offset_axis(self) -> usize {
        match self {
            Comp::Vz | Comp::My => 2,
            _ => 1,
        }
    }

    /// The scene-level component this overlay curve reports.
    fn diagram_component(self) -> DiagramComponent {
        match self {
            Comp::N => DiagramComponent::N,
            Comp::Vy => DiagramComponent::Vy,
            Comp::Vz => DiagramComponent::Vz,
            Comp::Mz => DiagramComponent::Mz,
            Comp::My => DiagramComponent::My,
        }
    }
}

/// Colour of the `min` bound: the component colour dimmed toward the neutral
/// baseline colour, so the two bounds of an envelope stay distinguishable.
fn lower_rgb(rgb: [u8; 3]) -> [u8; 3] {
    let mix = |v: u8, n: u8| -> u8 { ((v as u16 * 55 + n as u16 * 45) / 100) as u8 };
    [mix(rgb[0], 128), mix(rgb[1], 128), mix(rgb[2], 128)]
}

/// Per-member sampled geometry + forces for drawing.
struct MemberDiagram {
    pi: [f64; 3],
    pj: [f64; 3],
    length: f64,
    axes: ([f64; 3], [f64; 3], [f64; 3]),
    xs: Vec<f64>,
    /// Single-result mode: one force triple per `xs` entry.
    forces: Vec<SectionForces3D>,
    /// Envelope mode: one `(upper, lower)` pair per active component, each
    /// parallel to `xs`.  Empty in single-result mode.
    bounds: Vec<ComponentBounds>,
}

/// The two per-position bounds of one envelope component.
struct ComponentBounds {
    upper: Vec<f64>,
    lower: Vec<f64>,
}

/// Peak absolute value of each component across all drawn members.
#[derive(Default)]
struct Peaks {
    n: f64,
    vy: f64,
    vz: f64,
    mz: f64,
    my: f64,
}

impl Peaks {
    fn update(&mut self, f: &SectionForces3D) {
        self.n = self.n.max(f.n.abs());
        self.vy = self.vy.max(f.vy.abs());
        self.vz = self.vz.max(f.vz.abs());
        self.mz = self.mz.max(f.mz.abs());
        self.my = self.my.max(f.my.abs());
    }

    /// Fold one value of a single component (used by the envelope bounds).
    fn update_value(&mut self, c: Comp, value: f64) {
        let slot = match c {
            Comp::N => &mut self.n,
            Comp::Vy => &mut self.vy,
            Comp::Vz => &mut self.vz,
            Comp::Mz => &mut self.mz,
            Comp::My => &mut self.my,
        };
        *slot = slot.max(value.abs());
    }

    fn get(&self, c: Comp) -> f64 {
        match c {
            Comp::N => self.n,
            Comp::Vy => self.vy,
            Comp::Vz => self.vz,
            Comp::Mz => self.mz,
            Comp::My => self.my,
        }
    }
}

/// A world-space line segment of the diagram overlay (colour + stroke width).
pub(crate) struct DiagramLine {
    pub a: [f64; 3],
    pub b: [f64; 3],
    pub color: [u8; 3],
    pub width: f32,
}

/// A world-space anchor for a painter peak-value label.
pub(crate) struct DiagramLabel {
    pub pos: [f64; 3],
    pub text: String,
    pub color: [u8; 3],
}

/// One legend row: component label, colour, and its peak value.
pub(crate) struct DiagramLegendRow {
    pub label: String,
    pub color: [u8; 3],
    pub peak: f64,
}

/// Fully-computed diagram overlay in world space, shared by both renderers.
pub(crate) struct Diagrams {
    pub lines: Vec<DiagramLine>,
    pub labels: Vec<DiagramLabel>,
    pub legend: Vec<DiagramLegendRow>,
    pub scale: f64,
}

/// Sample the diagram overlay for the current selection / display flags.
///
/// Returns `None` when diagrams are disabled, no result is available, nothing
/// is selected (in selected-member mode), or every sample was degenerate.
///
/// View-only hidden members are skipped, matching the per-entity visibility of
/// the geometry ([`ResultDisplayState::hidden_members`]).  In selected-member
/// mode a hidden current member therefore draws nothing (returns `None`); in
/// *all members* mode only the visible members contribute lines, labels and
/// peaks.  The caller threads in the same [`ResultDisplayState`] the other
/// renderers already receive, so there is no second source of truth.
pub(crate) fn compute(
    scene: &ViewportScene,
    display: &ResultDisplayState,
    result: &FrameAnalysisResult3D,
    selection: SelectionState,
) -> Option<Diagrams> {
    if !display.show_diagrams {
        return None;
    }

    // Which members to draw.  Hidden members are filtered out here so both the
    // painter path and the GPU strip path honour the same visibility.
    let members: Vec<usize> = if display.diagram_all_members {
        (0..scene.n_members())
            .filter(|&mi| {
                scene
                    .member_ids
                    .get(mi)
                    .map_or(true, |&id| !display.is_member_hidden(id))
            })
            .collect()
    } else {
        match selection {
            SelectionState::Member(mid) => {
                // A hidden member draws nothing — even when it is the current
                // (selected) one.
                if display.is_member_hidden(mid) {
                    return None;
                }
                scene.member_index(mid).into_iter().collect()
            }
            _ => return None,
        }
    };
    if members.is_empty() {
        return None;
    }

    // Active components.  Chosen before sampling so an envelope only evaluates
    // the components it will actually draw.
    let mut comps: Vec<Comp> = Vec::new();
    if display.diagram_axial {
        comps.push(Comp::N);
    }
    if display.diagram_shear {
        comps.push(Comp::Vy);
        comps.push(Comp::Vz);
    }
    if display.diagram_moment {
        comps.push(Comp::Mz);
        comps.push(Comp::My);
    }
    if comps.is_empty() {
        return None;
    }

    // Envelope mode: the scene's sampler set carries the retained sources, so
    // both per-position bounds are drawn instead of one governing curve.
    let envelope = scene.diagram_loads().envelope().cloned();
    let is_envelope = envelope.is_some();

    // First pass: sample forces and accumulate per-component peaks.
    let mut data: Vec<MemberDiagram> = Vec::new();
    let mut peaks = Peaks::default();
    let mut lower_peaks = Peaks::default();
    for &mi in &members {
        let Some((ni, nj)) = scene.member_nodes.get(mi).copied() else {
            continue;
        };
        let pi = scene.node_positions[ni];
        let pj = scene.node_positions[nj];
        let Some(length) = scene.member_length(mi) else {
            continue;
        };
        if length < 1e-9 {
            continue;
        }
        let Some(axes) = scene.member_local_axes(mi) else {
            continue;
        };

        if let Some(env) = &envelope {
            let mut xs: Vec<f64> = Vec::new();
            let mut bounds: Vec<ComponentBounds> = Vec::with_capacity(comps.len());
            let mut ok = true;
            for &c in &comps {
                let samples =
                    match envelope_diagram(&env.sources, mi, c.diagram_component(), SAMPLES) {
                        Ok(samples) if samples.len() >= 2 => samples,
                        // A source that cannot be sampled draws nothing rather
                        // than a misleading partial bound.
                        _ => {
                            ok = false;
                            break;
                        }
                    };
                if xs.is_empty() {
                    xs = samples
                        .iter()
                        .map(|s| (s.x / length).clamp(0.0, 1.0))
                        .collect();
                }
                let mut upper = Vec::with_capacity(samples.len());
                let mut lower = Vec::with_capacity(samples.len());
                for s in &samples {
                    if !s.upper.is_finite() || !s.lower.is_finite() {
                        ok = false;
                        break;
                    }
                    peaks.update_value(c, s.upper);
                    lower_peaks.update_value(c, s.lower);
                    upper.push(s.upper);
                    lower.push(s.lower);
                }
                if !ok {
                    break;
                }
                bounds.push(ComponentBounds { upper, lower });
            }
            if ok && !bounds.is_empty() {
                data.push(MemberDiagram {
                    pi,
                    pj,
                    length,
                    axes,
                    xs,
                    forces: Vec::new(),
                    bounds,
                });
            }
            continue;
        }

        let mut xs = Vec::with_capacity(SAMPLES);
        let mut forces = Vec::with_capacity(SAMPLES);
        for s in 0..SAMPLES {
            let xi = s as f64 / (SAMPLES - 1) as f64;
            let Some(f) = scene.member_section_forces(mi, xi, result) else {
                continue;
            };
            if !f.max_abs().is_finite() {
                continue;
            }
            peaks.update(&f);
            xs.push(xi);
            forces.push(f);
        }
        if forces.len() >= 2 {
            data.push(MemberDiagram {
                pi,
                pj,
                length,
                axes,
                xs,
                forces,
                bounds: Vec::new(),
            });
        }
    }
    if data.is_empty() {
        return None;
    }

    let mut lines: Vec<DiagramLine> = Vec::new();
    let mut labels: Vec<DiagramLabel> = Vec::new();

    for m in &data {
        // Baseline along the undeformed member axis.
        lines.push(DiagramLine {
            a: m.pi,
            b: m.pj,
            color: [C_BASELINE.r(), C_BASELINE.g(), C_BASELINE.b()],
            width: BASELINE_W,
        });
        let amp = AMP_FRACTION * m.length * display.diagram_scale;
        for (ci, &c) in comps.iter().enumerate() {
            let dir = if c.offset_axis() == 2 {
                m.axes.2
            } else {
                m.axes.1
            };
            let rgb = c.rgb();
            // One scale for both bounds so `max` and `min` are comparable.
            let scale_peak = if is_envelope {
                peaks.get(c).max(lower_peaks.get(c))
            } else {
                peaks.get(c)
            };
            let inv_peak = if scale_peak > 0.0 {
                1.0 / scale_peak
            } else {
                0.0
            };

            let (upper_values, lower_values): (Vec<f64>, Option<Vec<f64>>) = if m.bounds.is_empty()
            {
                (m.forces.iter().map(|f| c.value(f)).collect(), None)
            } else {
                (
                    m.bounds[ci].upper.clone(),
                    Some(m.bounds[ci].lower.clone()),
                )
            };

            // Offset polyline, remembering the extreme sample.
            let mut bases: Vec<[f64; 3]> = Vec::with_capacity(m.xs.len());
            let mut tips: Vec<[f64; 3]> = Vec::with_capacity(m.xs.len());
            let mut peak_idx = 0usize;
            let mut peak_key = f64::NEG_INFINITY;
            for (k, &xi) in m.xs.iter().enumerate() {
                let value = upper_values[k];
                // Single results label the largest magnitude; an envelope's
                // upper bound is labelled at its maximum value.
                let key = if is_envelope { value } else { value.abs() };
                if key > peak_key {
                    peak_key = key;
                    peak_idx = k;
                }
                let offset = value * inv_peak * amp;
                let base = lerp(m.pi, m.pj, xi);
                let tip = [
                    base[0] + dir[0] * offset,
                    base[1] + dir[1] * offset,
                    base[2] + dir[2] * offset,
                ];
                bases.push(base);
                tips.push(tip);
            }

            // Hatching from baseline to the upper offset curve.
            for k in (0..tips.len()).step_by(HATCH_STEP.max(1)) {
                lines.push(DiagramLine {
                    a: bases[k],
                    b: tips[k],
                    color: rgb,
                    width: HATCH_W,
                });
            }
            // Offset polyline.
            for k in 1..tips.len() {
                lines.push(DiagramLine {
                    a: tips[k - 1],
                    b: tips[k],
                    color: rgb,
                    width: POLYLINE_W,
                });
            }
            if peaks.get(c) > 0.0 {
                labels.push(DiagramLabel {
                    pos: tips[peak_idx],
                    text: if is_envelope {
                        format!("{} max={}", c.label(), fmt_eng(upper_values[peak_idx]))
                    } else {
                        format!("{}={}", c.label(), fmt_eng(upper_values[peak_idx]))
                    },
                    color: rgb,
                });
            }

            if let Some(lower_values) = &lower_values {
                // The `min` bound: same geometry, dimmer/thinner, no hatching
                // (the hatching already marks the diagram area).
                let lower_col = lower_rgb(rgb);
                let mut lower_tips: Vec<[f64; 3]> = Vec::with_capacity(m.xs.len());
                let mut min_idx = 0usize;
                let mut min_value = f64::INFINITY;
                for (k, &xi) in m.xs.iter().enumerate() {
                    let value = lower_values[k];
                    if value < min_value {
                        min_value = value;
                        min_idx = k;
                    }
                    let offset = value * inv_peak * amp;
                    let base = lerp(m.pi, m.pj, xi);
                    lower_tips.push([
                        base[0] + dir[0] * offset,
                        base[1] + dir[1] * offset,
                        base[2] + dir[2] * offset,
                    ]);
                }
                for k in 1..lower_tips.len() {
                    lines.push(DiagramLine {
                        a: lower_tips[k - 1],
                        b: lower_tips[k],
                        color: lower_col,
                        width: LOWER_POLYLINE_W,
                    });
                }
                if lower_peaks.get(c) > 0.0 {
                    labels.push(DiagramLabel {
                        pos: lower_tips[min_idx],
                        text: format!("{} min={}", c.label(), fmt_eng(min_value)),
                        color: lower_col,
                    });
                }
            }
        }
    }

    let legend = if is_envelope {
        comps
            .iter()
            .flat_map(|&c| {
                [
                    DiagramLegendRow {
                        label: format!("{} max", c.label()),
                        color: c.rgb(),
                        peak: peaks.get(c),
                    },
                    DiagramLegendRow {
                        label: format!("{} min", c.label()),
                        color: lower_rgb(c.rgb()),
                        peak: lower_peaks.get(c),
                    },
                ]
            })
            .collect()
    } else {
        comps
            .iter()
            .map(|&c| DiagramLegendRow {
                label: c.label().to_string(),
                color: c.rgb(),
                peak: peaks.get(c),
            })
            .collect()
    };

    Some(Diagrams {
        lines,
        labels,
        legend,
        scale: display.diagram_scale,
    })
}

/// Draw the full internal-force diagram overlay with the painter (Software
/// renderer).  No-op when disabled or when nothing is available to draw.
pub fn show_diagrams(
    app: &ViewportApp,
    scene: &ViewportScene,
    rect: egui::Rect,
    painter: &egui::Painter,
) {
    let Some(result) = app.analysis_result() else {
        return;
    };
    let Some(d) = compute(scene, &app.display, result, app.selection) else {
        return;
    };
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    if w < 10.0 || h < 10.0 {
        return;
    }
    for l in &d.lines {
        if let (Some(a), Some(b)) = (
            project(&app.camera, l.a, w, h, rect),
            project(&app.camera, l.b, w, h, rect),
        ) {
            let col = egui::Color32::from_rgb(l.color[0], l.color[1], l.color[2]);
            painter.line_segment([a, b], egui::Stroke::new(l.width, col));
        }
    }
    paint_labels(&app.camera, &d, w, h, rect, painter);
    draw_legend(painter, rect, &d, ViewportPalette::for_theme(app.dark_mode));
}

/// Painter-only companion used in GPU mode: the 3-D strips are drawn by the
/// renderer, so only the peak-value labels and the legend are painted here.
pub fn show_diagram_labels(
    app: &ViewportApp,
    scene: &ViewportScene,
    rect: egui::Rect,
    painter: &egui::Painter,
) {
    let Some(result) = app.analysis_result() else {
        return;
    };
    let Some(d) = compute(scene, &app.display, result, app.selection) else {
        return;
    };
    let (w, h) = (rect.width() as f64, rect.height() as f64);
    if w < 10.0 || h < 10.0 {
        return;
    }
    paint_labels(&app.camera, &d, w, h, rect, painter);
    draw_legend(painter, rect, &d, ViewportPalette::for_theme(app.dark_mode));
}

/// Paint the projected peak-value labels.
fn paint_labels(
    cam: &Camera3D,
    d: &Diagrams,
    w: f64,
    h: f64,
    rect: egui::Rect,
    painter: &egui::Painter,
) {
    for lb in &d.labels {
        if let Some(p) = project(cam, lb.pos, w, h, rect) {
            painter.text(
                p + egui::vec2(4.0, -4.0),
                egui::Align2::LEFT_BOTTOM,
                &lb.text,
                egui::FontId::proportional(10.0),
                egui::Color32::from_rgb(lb.color[0], lb.color[1], lb.color[2]),
            );
        }
    }
}

/// Short scale legend with the peak value of each active component.
///
/// The box fill / border / text come from the active theme's
/// [`ViewportPalette`], so the legend reads correctly on both the dark and
/// the light canvas (Phase P7-3).
fn draw_legend(painter: &egui::Painter, rect: egui::Rect, d: &Diagrams, pal: ViewportPalette) {
    if d.legend.is_empty() {
        return;
    }
    let pad = 8.0;
    let line_h = 14.0;
    let swatch = 10.0;
    let width = 150.0;
    let height = line_h * (d.legend.len() as f32 + 2.0) + pad;
    let origin = egui::pos2(rect.max.x - width - 10.0, rect.max.y - height - 10.0);
    painter.rect_filled(
        egui::Rect::from_min_size(origin, egui::vec2(width, height)),
        4.0,
        pal.legend_bg,
    );
    painter.rect_stroke(
        egui::Rect::from_min_size(origin, egui::vec2(width, height)),
        4.0,
        egui::Stroke::new(1.0_f32, pal.legend_border),
    );

    let mut y = origin.y + pad * 0.5;
    painter.text(
        egui::pos2(origin.x + pad, y),
        egui::Align2::LEFT_TOP,
        format!("Force diagrams (x{:.2})", d.scale),
        egui::FontId::proportional(11.0),
        pal.label,
    );
    y += line_h;
    for row in &d.legend {
        let sw = egui::Rect::from_min_size(
            egui::pos2(origin.x + pad, y + 2.0),
            egui::vec2(swatch, swatch),
        );
        painter.rect_filled(
            sw,
            1.0,
            egui::Color32::from_rgb(row.color[0], row.color[1], row.color[2]),
        );
        painter.text(
            egui::pos2(origin.x + pad + swatch + 6.0, y),
            egui::Align2::LEFT_TOP,
            format!("{}  peak {}", row.label, fmt_eng(row.peak)),
            egui::FontId::proportional(10.0),
            pal.label,
        );
        y += line_h;
    }
    painter.text(
        egui::pos2(origin.x + pad, y),
        egui::Align2::LEFT_TOP,
        "local axes; N, N\u{00b7}m",
        egui::FontId::proportional(9.0),
        pal.help,
    );
}

/// Project a world point to screen space, or `None` if not visible.
fn project(cam: &Camera3D, p: [f64; 3], w: f64, h: f64, rect: egui::Rect) -> Option<egui::Pos2> {
    cam.project(p, w, h)
        .map(|s| egui::pos2(rect.min.x + s.x as f32, rect.min.y + s.y as f32))
}

/// Linear interpolation between two world points.
fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + t * (b[0] - a[0]),
        a[1] + t * (b[1] - a[1]),
        a[2] + t * (b[2] - a[2]),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use viewport_poc::edit_model::{
        EditModel, LoadCaseId, MemberId, MemberUniformLoad3D, NodalLoadSpec,
    };
    use viewport_poc::scene::{EnvelopeDiagramData, EnvelopeDiagramSource, MemberLoadSet};

    /// Two collinear members (N0–N1–N2): fixed at N0, loaded at N2.
    fn solved_two_member() -> (ViewportScene, FrameAnalysisResult3D, [MemberId; 2]) {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(6.0, 0.0, 0.0).unwrap();
        let m0 = m.add_member(a, b).unwrap();
        let m1 = m.add_member(b, c).unwrap();
        m.fix_node(a).unwrap();
        m.set_nodal_load(c, NodalLoadSpec::new(0.0, -1000.0, 0.0, 0.0, 0.0, 0.0))
            .unwrap();
        let scene = ViewportScene::from_edit_model(&m);
        let res = m.to_frame_model().unwrap().solve().unwrap();
        (scene, res, [m0, m1])
    }

    fn baseline_count(d: &Diagrams) -> usize {
        let c = [C_BASELINE.r(), C_BASELINE.g(), C_BASELINE.b()];
        d.lines.iter().filter(|l| l.color == c).count()
    }

    #[test]
    fn all_members_mode_skips_hidden_members() {
        let (scene, res, [m0, _m1]) = solved_two_member();
        let mut display = ResultDisplayState::default();
        display.show_diagrams = true;
        display.diagram_all_members = true;

        // Nothing hidden → one baseline per member.
        let all = compute(&scene, &display, &res, SelectionState::None).unwrap();
        assert_eq!(baseline_count(&all), 2);

        // Hide one member → it contributes no lines (or labels).
        display.hide_member(m0);
        let filtered = compute(&scene, &display, &res, SelectionState::None).unwrap();
        assert_eq!(baseline_count(&filtered), 1);
        assert!(!filtered.legend.is_empty());
    }

    #[test]
    fn hidden_selected_member_draws_nothing() {
        let (scene, res, [m0, _m1]) = solved_two_member();
        let mut display = ResultDisplayState::default();
        display.show_diagrams = true;
        display.diagram_all_members = false;

        // Visible selected member → Some.
        assert!(compute(&scene, &display, &res, SelectionState::Member(m0)).is_some());

        // Hidden selected member → None (draw nothing).
        display.hide_member(m0);
        assert!(compute(&scene, &display, &res, SelectionState::Member(m0)).is_none());
    }

    #[test]
    fn hiding_every_member_draws_nothing() {
        let (scene, res, [m0, m1]) = solved_two_member();
        let mut display = ResultDisplayState::default();
        display.show_diagrams = true;
        display.diagram_all_members = true;
        display.hide_member(m0);
        display.hide_member(m1);
        assert!(compute(&scene, &display, &res, SelectionState::None).is_none());
    }

    /// Envelope mode draws **two** curves per active component and labels them
    /// `max` / `min` in the legend — the renderer consumes the per-position
    /// sampler rather than one governing curve.
    #[test]
    fn envelope_mode_draws_both_bounds() {
        // Cantilever with two UDL sources of different magnitude: the larger
        // load governs the minimum everywhere, the smaller the maximum.
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(6.0, 0.0, 0.0).unwrap();
        let mem = m.add_member(a, b).unwrap();
        m.fix_node(a).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -1000.0, 0.0))
            .unwrap();
        let heavy = m.add_load_case("HEAVY").unwrap();
        m.set_active_case(heavy).unwrap();
        m.set_member_uniform_load(mem, MemberUniformLoad3D::new(0.0, -3000.0, 0.0))
            .unwrap();

        let source = |case: LoadCaseId, index: usize| {
            let result = m.to_frame_model_for_case(case).unwrap().solve().unwrap();
            EnvelopeDiagramSource {
                index,
                name: format!("S{index}"),
                result,
                loads: MemberLoadSet::from_case(&m, case),
            }
        };
        let light = source(LoadCaseId(0), 0);
        let shown = light.result.clone();
        let data = Arc::new(EnvelopeDiagramData {
            sources: vec![light, source(heavy, 1)],
        });

        let mut scene = ViewportScene::from_edit_model(&m);
        scene.set_diagram_loads(MemberLoadSet::from_envelope(data));

        let mut display = ResultDisplayState::default();
        display.show_diagrams = true;
        display.diagram_moment = true;
        display.diagram_axial = false;
        display.diagram_shear = false;

        let d = compute(&scene, &display, &shown, SelectionState::Member(mem))
            .expect("an envelope with retained sources draws");
        assert!(
            d.labels.iter().any(|l| l.text.starts_with("Mz max=")),
            "labels: {:?}",
            d.labels.iter().map(|l| &l.text).collect::<Vec<_>>()
        );
        assert!(d.labels.iter().any(|l| l.text.starts_with("Mz min=")));
        assert!(d.legend.iter().any(|r| r.label == "Mz max"));
        assert!(d.legend.iter().any(|r| r.label == "Mz min"));
        // The min bound is drawn in its own (dimmed) colour.
        let lower = lower_rgb(Comp::Mz.rgb());
        assert!(d.lines.iter().any(|l| l.color == lower));
        // Both bounds use one scale: the min peak (54 000 N·m) is larger, so
        // the legend reports it.
        let min_peak = d
            .legend
            .iter()
            .find(|r| r.label == "Mz min")
            .map(|r| r.peak)
            .unwrap();
        assert!((min_peak - 54_000.0).abs() < 1e-6, "min peak {min_peak}");
    }
}
