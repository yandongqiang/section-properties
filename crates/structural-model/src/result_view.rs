//! GUI-free result-viewing settings (results & construction-stage display
//! round, 2026-12): **View Options for C.S.**, the construction-stage
//! timeline driven by the viewport slider, and editable **legends**.
//!
//! Civil NX: *View › View Options for C.S.* controls how elements that are
//! not active in the current stage are drawn, and the *Stage* selector in the
//! Results tab switches the displayed stage / step (midas Civil online help,
//! "Construction Stage" display and *Contour* legend options: ranges,
//! number of colours).  The exact option set and defaults are not documented
//! in the parts of the help we could read, so the defaults below are GUI
//! choices (partial): inactive members greyed, unborn members shown,
//! cumulative step results.
//!
//! Everything here is stored with the project (inside the additive
//! `"views"` block, see [`crate::views::ProjectViews`]); defaults are not
//! written, so files without these options stay byte-identical.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::edit_model::{EditModel, MemberId};
use crate::stage::{ConstructionData, StageResults};
use structural_analysis::FrameAnalysisResult3D;

// ── View Options for C.S. ───────────────────────────────────────────────

/// How members that are not active at the displayed stage are drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum InactiveStyle {
    /// Not drawn.
    Hide,
    /// Drawn in a muted grey.
    #[default]
    Grey,
    /// Drawn as a thin line (no section solid).
    Wireframe,
}

impl InactiveStyle {
    pub const ALL: [InactiveStyle; 3] = [
        InactiveStyle::Hide,
        InactiveStyle::Grey,
        InactiveStyle::Wireframe,
    ];
    pub fn label(self) -> &'static str {
        match self {
            InactiveStyle::Hide => "Hide",
            InactiveStyle::Grey => "Grey",
            InactiveStyle::Wireframe => "Wireframe",
        }
    }
}

/// Which result is shown while the slider moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StageResultSource {
    /// Cumulative total at the step (Civil NX stage/step results).
    #[default]
    Total,
    /// Increment of this step only (total − previous step).
    Increment,
    /// Always the final step (geometry still follows the slider).
    Final,
}

impl StageResultSource {
    pub const ALL: [StageResultSource; 3] = [
        StageResultSource::Total,
        StageResultSource::Increment,
        StageResultSource::Final,
    ];
    pub fn label(self) -> &'static str {
        match self {
            StageResultSource::Total => "Cumulative (step total)",
            StageResultSource::Increment => "Increment of the step",
            StageResultSource::Final => "Final stage",
        }
    }
}

/// View Options for C.S.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CsViewOptions {
    /// Style of members not active at the displayed stage.
    pub inactive_style: InactiveStyle,
    /// Draw members whose group has not been activated yet (otherwise they
    /// are hidden whatever the style; removed members follow the style).
    pub show_unborn: bool,
    /// Highlight members activated in the displayed stage.
    pub highlight_new: bool,
    /// Result shown while stepping.
    pub result_source: StageResultSource,
}

impl Default for CsViewOptions {
    fn default() -> Self {
        Self {
            inactive_style: InactiveStyle::Grey,
            show_unborn: true,
            highlight_new: true,
            result_source: StageResultSource::Total,
        }
    }
}

impl CsViewOptions {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// State of one member at a stage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemberStageState {
    /// Active, and already active at the previous stage.
    Active,
    /// Activated in this stage.
    New,
    /// Not activated yet.
    Unborn,
    /// Was active earlier, removed since.
    Removed,
}

impl MemberStageState {
    pub fn is_active(self) -> bool {
        matches!(self, MemberStageState::Active | MemberStageState::New)
    }
}

/// Members active at the end of stage `si` (model order).  Members in no
/// structure group are always active (Civil NX: ungrouped elements belong
/// to every stage).
pub fn stage_active_members(cs: &ConstructionData, model: &EditModel, si: usize) -> Vec<bool> {
    walk_stages(cs, model, si, |_, _| {})
}

/// Activation after each stage `0..=last` (one pass, `O(members + group
/// entries)` per stage; member lookup by hash map — the linear
/// `member_index` made a 10 k-member model take ~0.5 s per slider step).
fn walk_stages(
    cs: &ConstructionData,
    model: &EditModel,
    last: usize,
    mut f: impl FnMut(usize, &[bool]),
) -> Vec<bool> {
    let index: std::collections::HashMap<u32, usize> = model
        .members()
        .iter()
        .enumerate()
        .map(|(i, m)| (m.id.0, i))
        .collect();
    let mut groups: std::collections::HashMap<&str, Vec<usize>> = std::collections::HashMap::new();
    let mut on = vec![true; model.members().len()];
    for g in &cs.structure_groups {
        let v = groups.entry(g.name.as_str()).or_default();
        for id in &g.ids {
            if let Some(&i) = index.get(id) {
                v.push(i);
                on[i] = false;
            }
        }
    }
    for (k, s) in cs.stages.iter().enumerate().take(last + 1) {
        for g in &s.elements_off {
            for &i in groups.get(g.as_str()).map(Vec::as_slice).unwrap_or(&[]) {
                on[i] = false;
            }
        }
        for a in &s.elements_on {
            for &i in groups
                .get(a.group.as_str())
                .map(Vec::as_slice)
                .unwrap_or(&[])
            {
                on[i] = true;
            }
        }
        f(k, &on);
    }
    on
}

/// Per-member state at stage `si` (model order).
pub fn member_stage_states(
    cs: &ConstructionData,
    model: &EditModel,
    si: usize,
) -> Vec<MemberStageState> {
    let n = model.members().len();
    let mut ever = vec![false; n];
    let mut prev = vec![false; n];
    let cur = walk_stages(cs, model, si, |s, on| {
        if s < si {
            prev.copy_from_slice(on);
            for (e, p) in ever.iter_mut().zip(on) {
                *e |= *p;
            }
        }
    });
    (0..n)
        .map(|i| match (cur[i], si > 0 && prev[i], ever[i]) {
            (true, true, _) => MemberStageState::Active,
            (true, false, _) => {
                if si == 0 {
                    MemberStageState::Active
                } else {
                    MemberStageState::New
                }
            }
            (false, _, true) => MemberStageState::Removed,
            (false, _, false) => MemberStageState::Unborn,
        })
        .collect()
}

/// Members to draw as inactive (`hidden` = not drawn at all) under `opts`.
pub fn inactive_display_sets(
    model: &EditModel,
    states: &[MemberStageState],
    opts: &CsViewOptions,
) -> (Vec<MemberId>, Vec<MemberId>) {
    let mut styled = Vec::new();
    let mut hidden = Vec::new();
    for (m, s) in model.members().iter().zip(states) {
        match s {
            MemberStageState::Active | MemberStageState::New => {}
            MemberStageState::Unborn if !opts.show_unborn => hidden.push(m.id),
            _ if opts.inactive_style == InactiveStyle::Hide => hidden.push(m.id),
            _ => styled.push(m.id),
        }
    }
    (styled, hidden)
}

// ── Stage timeline (viewport slider) ────────────────────────────────────

/// One slider position.
#[derive(Debug, Clone, PartialEq)]
pub struct TimelineEntry {
    /// Stage index.
    pub stage: usize,
    /// Step within the stage (0 = first / instantaneous step).
    pub step: usize,
    /// Global time (days) — `None` before the stages were analysed.
    pub time: Option<f64>,
    /// Index into the analysed steps (`StageResults` step id), if solved.
    pub result_step: Option<usize>,
}

/// Slider positions: every analysed step when results are current,
/// otherwise one position per defined stage (geometry preview only).
pub fn timeline(cs: &ConstructionData, results: Option<&StageResults>) -> Vec<TimelineEntry> {
    if let Some(r) = results
        && r.n_steps() > 0
    {
        return r
            .result
            .steps
            .iter()
            .enumerate()
            .map(|(i, s)| TimelineEntry {
                stage: s.stage,
                step: s.step,
                time: Some(s.time),
                result_step: Some(i),
            })
            .collect();
    }
    (0..cs.stages.len())
        .map(|si| TimelineEntry {
            stage: si,
            step: 0,
            time: None,
            result_step: None,
        })
        .collect()
}

/// Slider label: `"<stage>  ·  step k  ·  t = … d"`.
pub fn timeline_label(cs: &ConstructionData, e: &TimelineEntry) -> String {
    let name = cs
        .stages
        .get(e.stage)
        .map(|s| s.name.as_str())
        .unwrap_or("?");
    let step = if e.step == 0 {
        nx_i18n::trf!("first step", "首步")
    } else {
        nx_i18n::trf!("step {}", "第 {} 步", e.step)
    };
    match e.time {
        Some(t) => format!("{name} · {step} · t = {t:.2} d"),
        None => format!("{name} · {}", nx_i18n::trf!("not analysed", "未分析")),
    }
}

/// Step `i` moved by `delta`, clamped to the timeline.
pub fn step_index(len: usize, i: usize, delta: i64) -> usize {
    if len == 0 {
        return 0;
    }
    (i as i64 + delta).clamp(0, len as i64 - 1) as usize
}

/// Result to display at analysed step `step` for `source` (exactly the
/// dialog's `step_result` for [`StageResultSource::Total`]).
pub fn stage_step_display(
    r: &StageResults,
    step: usize,
    source: StageResultSource,
) -> Option<FrameAnalysisResult3D> {
    let n = r.n_steps();
    match source {
        StageResultSource::Total => r.step_result(step),
        StageResultSource::Final => r.step_result(n.checked_sub(1)?),
        StageResultSource::Increment => {
            let cur = r.result.steps.get(step)?;
            let Some(prev) = step.checked_sub(1).and_then(|p| r.result.steps.get(p)) else {
                return r.step_result(step);
            };
            let sub =
                |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x - y).collect::<Vec<_>>();
            let mut inc = cur.total.clone();
            inc.u = sub(&cur.total.u, &prev.total.u);
            inc.r = sub(&cur.total.r, &prev.total.r);
            inc.f = cur
                .total
                .f
                .iter()
                .zip(&prev.total.f)
                .map(|(a, b)| std::array::from_fn(|k| a[k] - b[k]))
                .collect();
            Some(r.result.to_result(&inc))
        }
    }
}

// ── Legends ─────────────────────────────────────────────────────────────

/// Colour of values outside a manual legend range.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum OutOfRange {
    /// End colours of the map (clamped).
    #[default]
    Clamp,
    /// Neutral grey.
    Grey,
    /// Magenta (stands out against every map).
    Magenta,
}

impl OutOfRange {
    pub const ALL: [OutOfRange; 3] = [OutOfRange::Clamp, OutOfRange::Grey, OutOfRange::Magenta];
    pub fn label(self) -> &'static str {
        match self {
            OutOfRange::Clamp => "Clamp to end colours",
            OutOfRange::Grey => "Grey",
            OutOfRange::Magenta => "Magenta",
        }
    }
    /// RGB of the out-of-range colour (`None` = clamp).
    pub fn rgb(self) -> Option<[u8; 3]> {
        match self {
            OutOfRange::Clamp => None,
            OutOfRange::Grey => Some([128, 128, 128]),
            OutOfRange::Magenta => Some([230, 40, 200]),
        }
    }
}

/// Orientation of a colour legend (PP1 post-processing visualisation).
/// Vertical (right side of the viewport) is the default; horizontal keeps
/// the pre-PP1 layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LegendOrientation {
    /// Vertical bar on the right, max at the top, tick labels to its left.
    #[default]
    Vertical,
    /// Horizontal bar (displacement top-right, plate / solid top-left).
    Horizontal,
}

impl LegendOrientation {
    pub const ALL: [LegendOrientation; 2] =
        [LegendOrientation::Vertical, LegendOrientation::Horizontal];
    pub fn label(self) -> &'static str {
        match self {
            LegendOrientation::Vertical => "Vertical (right side)",
            LegendOrientation::Horizontal => "Horizontal",
        }
    }
}

/// Legend of one result mode (key e.g. `"displacement"`, `"plate:Mx"`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LegendSettings {
    /// Use the manual `[min, max]` instead of the automatic range; the
    /// range then stays fixed when the case changes ("lock").
    pub manual: bool,
    pub min: f64,
    pub max: f64,
    /// Automatic ("nice") ticks; otherwise `divisions` equal steps.
    pub auto_divisions: bool,
    pub divisions: u32,
    /// Symmetric range `±max(|min|, |max|)` (signed quantities).
    pub symmetric: bool,
    pub out_of_range: OutOfRange,
    /// Bar orientation (PP1; default vertical on the right).
    pub orientation: LegendOrientation,
    /// Bar length in points (PP1; GUI-editable, clamped on use).
    pub length_px: f32,
    /// Margin from the anchored viewport side in points (PP1).
    pub offset_x: f32,
    /// Margin from the viewport top in points (PP1; stacking adds to it).
    pub offset_y: f32,
}

impl Default for LegendSettings {
    fn default() -> Self {
        Self {
            manual: false,
            min: 0.0,
            max: 0.0,
            auto_divisions: true,
            divisions: 4,
            symmetric: false,
            out_of_range: OutOfRange::Clamp,
            orientation: LegendOrientation::Vertical,
            length_px: 260.0,
            offset_x: 24.0,
            offset_y: 16.0,
        }
    }
}

/// Bar length accepted by the GUI (points).
pub const LEGEND_LENGTH_PX: std::ops::RangeInclusive<f32> = 120.0..=520.0;
/// Legend margin accepted by the GUI (points).
pub const LEGEND_OFFSET_PX: std::ops::RangeInclusive<f32> = 0.0..=240.0;
/// Width of a vertical legend frame: tick labels + bar + padding.
pub const LEGEND_VERTICAL_W: f32 = 118.0;
/// Height of a horizontal legend frame (title + bar + tick labels).
pub const LEGEND_HORIZONTAL_H: f32 = 56.0;
/// Title band above the bar of a vertical legend.
pub const LEGEND_TITLE_H: f32 = 20.0;

/// Divisions accepted by the GUI.
pub const LEGEND_DIVISIONS: std::ops::RangeInclusive<u32> = 1..=24;

impl LegendSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Lock the legend at the given automatic range (the "lock" button).
    pub fn lock_at(&mut self, lo: f64, hi: f64) {
        self.manual = true;
        self.min = lo;
        self.max = hi;
    }

    /// Effective `[lo, hi]` for the automatic range `[auto_lo, auto_hi]`.
    pub fn range(&self, auto_lo: f64, auto_hi: f64) -> (f64, f64) {
        let (mut lo, mut hi) =
            if self.manual && self.min.is_finite() && self.max.is_finite() && self.max > self.min {
                (self.min, self.max)
            } else {
                (auto_lo, auto_hi)
            };
        if self.symmetric {
            let a = lo.abs().max(hi.abs());
            lo = -a;
            hi = a;
        }
        (lo, hi)
    }

    /// Tick values for `[lo, hi]` (from [`Self::range`]).
    pub fn ticks(&self, lo: f64, hi: f64) -> Vec<f64> {
        if !(lo.is_finite() && hi.is_finite()) || hi <= lo {
            return vec![lo];
        }
        if self.auto_divisions {
            return nice_ticks(lo, hi, 4);
        }
        let n = self
            .divisions
            .clamp(*LEGEND_DIVISIONS.start(), *LEGEND_DIVISIONS.end());
        (0..=n)
            .map(|k| lo + (hi - lo) * k as f64 / n as f64)
            .collect()
    }

    /// Colour-map parameter of `x` in `[lo, hi]`: `Ok(t ∈ [0, 1])`, or
    /// `Err(rgb)` for an out-of-range value with a dedicated colour.  With
    /// manual divisions the parameter is banded (one colour per division).
    pub fn colour_t(&self, x: f64, lo: f64, hi: f64) -> Result<f64, [u8; 3]> {
        if !x.is_finite() {
            // B1a: no value (NaN node of a custom field) is neutral
            // grey, not the low-end colour — a soil-pressure node
            // without a spring must not look like zero pressure.
            // (Diff-cloud NaN nodes get the same honest grey.)
            return Err([128, 128, 128]);
        }
        let span = hi - lo;
        if span.abs() < 1e-300 {
            return Ok(0.5);
        }
        let tol = 1e-9 * span.abs();
        if (x < lo - tol || x > hi + tol)
            && let Some(c) = self.out_of_range.rgb()
        {
            return Err(c);
        }
        let mut t = ((x - lo) / span).clamp(0.0, 1.0);
        if !self.auto_divisions {
            let n = self
                .divisions
                .clamp(*LEGEND_DIVISIONS.start(), *LEGEND_DIVISIONS.end())
                as f64;
            t = ((t * n).floor().min(n - 1.0) + 0.5) / n;
        }
        Ok(t)
    }

    /// Bar length clamped to the GUI range (non-finite → default).
    pub fn length(&self) -> f32 {
        if self.length_px.is_finite() {
            self.length_px
                .clamp(*LEGEND_LENGTH_PX.start(), *LEGEND_LENGTH_PX.end())
        } else {
            Self::default().length_px
        }
    }

    /// Margins clamped to the GUI range (non-finite → default).
    pub fn offsets(&self) -> (f32, f32) {
        let d = Self::default();
        let cl = |v: f32, dv: f32| {
            if v.is_finite() {
                v.clamp(*LEGEND_OFFSET_PX.start(), *LEGEND_OFFSET_PX.end())
            } else {
                dv
            }
        };
        (cl(self.offset_x, d.offset_x), cl(self.offset_y, d.offset_y))
    }

    /// Frame size `(width, height)` in points for the current orientation.
    pub fn frame_size(&self) -> (f32, f32) {
        match self.orientation {
            LegendOrientation::Vertical => {
                (LEGEND_VERTICAL_W, self.length() + LEGEND_TITLE_H + 16.0)
            }
            LegendOrientation::Horizontal => (self.length() + 20.0, LEGEND_HORIZONTAL_H),
        }
    }

    /// Frame top-left inside a viewport of `vw × vh` points.  `right` =
    /// anchored to the right side (vertical legends and the displacement
    /// legend; the plate / solid horizontal legend anchors left).
    /// `stack` = extra downward shift when several vertical legends share
    /// the right side (PP1 stacking: plate / solid first, displacement
    /// below it), so frames never overlap.  The result is clamped into
    /// the viewport when the frame fits.
    pub fn frame_origin(&self, vw: f32, vh: f32, right: bool, stack: f32) -> (f32, f32) {
        let (w, h) = self.frame_size();
        let (ox, oy) = self.offsets();
        let x = if right { vw - ox - w } else { ox };
        let y = oy + stack.max(0.0);
        (
            x.clamp(0.0, (vw - w).max(0.0)),
            y.clamp(0.0, (vh - h).max(0.0)),
        )
    }
}

/// Downward shift of the second vertical legend stacked under a first one
/// of height `first_h` (frame height + gap); `0` when the first legend is
/// horizontal (it sits top-left, the displacement legend top-right).
pub fn legend_stack_offset(first: &LegendSettings) -> f32 {
    match first.orientation {
        LegendOrientation::Vertical => first.frame_size().1 + 10.0,
        LegendOrientation::Horizontal => 0.0,
    }
}

// ── Post-processing visualisation settings (PP1) ────────────────────────

/// Contour lines / extrema markers / probe / section-resultant display
/// settings (PP1).  Stored in the project file (`views.post_viz`), not
/// written at defaults; every value is GUI-editable with a reset.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PostVizSettings {
    /// Draw contour lines (marching triangles) on plate / solid contours.
    pub contour_lines: bool,
    /// Number of interior contour levels (equal spacing over the legend
    /// range).
    pub contour_levels: u32,
    /// Numeric labels on contour lines (thinned in screen space).
    pub contour_labels: bool,
    /// Contour line width in points.
    pub contour_width: f32,
    /// Max / min markers with values on the displayed contour field.
    pub extrema_markers: bool,
    /// Probe sampling points along a beam axis / polyline.
    pub probe_samples: u32,
    /// Sampling points of the stress-distribution curve along a cut.
    pub section_samples: u32,
}

impl Default for PostVizSettings {
    fn default() -> Self {
        Self {
            contour_lines: true,
            contour_levels: 8,
            contour_labels: true,
            contour_width: 1.2,
            extrema_markers: true,
            probe_samples: 41,
            section_samples: 41,
        }
    }
}

/// Contour level count accepted by the GUI.
pub const CONTOUR_LEVELS: std::ops::RangeInclusive<u32> = 1..=24;
/// Probe / section sample count accepted by the GUI.
pub const PROBE_SAMPLES: std::ops::RangeInclusive<u32> = 5..=201;
/// Contour line width accepted by the GUI (points).
pub const CONTOUR_WIDTH: std::ops::RangeInclusive<f32> = 0.5..=3.0;

impl PostVizSettings {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    /// Sanitised copy (hand-edited project files cannot break the GUI).
    pub fn sanitised(self) -> Self {
        Self {
            contour_levels: self
                .contour_levels
                .clamp(*CONTOUR_LEVELS.start(), *CONTOUR_LEVELS.end()),
            contour_width: if self.contour_width.is_finite() {
                self.contour_width
                    .clamp(*CONTOUR_WIDTH.start(), *CONTOUR_WIDTH.end())
            } else {
                Self::default().contour_width
            },
            probe_samples: self
                .probe_samples
                .clamp(*PROBE_SAMPLES.start(), *PROBE_SAMPLES.end()),
            section_samples: self
                .section_samples
                .clamp(*PROBE_SAMPLES.start(), *PROBE_SAMPLES.end()),
            ..self
        }
    }
}

/// "Nice" ticks covering `[lo, hi]` (about `n` intervals, multiples of a
/// 1 / 2 / 2.5 / 5 step, always including the ends' nearest ticks inside).
pub fn nice_ticks(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    if !(lo.is_finite() && hi.is_finite()) || hi <= lo || n == 0 {
        return vec![lo];
    }
    let raw = (hi - lo) / n as f64;
    let mag = 10f64.powf(raw.log10().floor());
    let step = [1.0, 2.0, 2.5, 5.0, 10.0]
        .iter()
        .map(|m| m * mag)
        .find(|s| *s >= raw)
        .unwrap_or(10.0 * mag);
    let mut v = (lo / step).ceil() * step;
    let mut out = Vec::new();
    while v <= hi * (1.0 + 1e-12) + 1e-12 * step {
        out.push(if v.abs() < step * 1e-9 { 0.0 } else { v });
        v += step;
    }
    out
}

/// Legend settings per result-mode key.
pub type Legends = BTreeMap<String, LegendSettings>;

/// Legend key of the displacement contour.
pub const LEGEND_DISPLACEMENT: &str = "displacement";

/// Legend key of the B1a soil-pressure cloud.
pub const LEGEND_SOIL_PRESSURE: &str = crate::surface_spring::SOIL_PRESSURE_LEGEND_KEY;

/// Legend key of a plate contour component.
pub fn plate_legend_key(label: &str) -> String {
    format!("plate:{label}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stage::{GroupActivation, NamedGroup, StageDef};

    fn staged() -> EditModel {
        crate::stage::p8_demo_bridge()
    }

    #[test]
    fn member_states_follow_activation_and_removal() {
        let mut m = EditModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        let m1 = m.add_member(a, b).unwrap();
        let m2 = m.add_member(b, c).unwrap();
        let mut cs = ConstructionData::default();
        cs.structure_groups.push(NamedGroup {
            name: "G1".into(),
            ids: vec![m1.0],
        });
        cs.structure_groups.push(NamedGroup {
            name: "G2".into(),
            ids: vec![m2.0],
        });
        let on = |g: &str| GroupActivation {
            group: g.into(),
            age: 7.0,
        };
        cs.stages.push(StageDef {
            name: "S1".into(),
            elements_on: vec![on("G1")],
            ..Default::default()
        });
        cs.stages.push(StageDef {
            name: "S2".into(),
            elements_on: vec![on("G2")],
            ..Default::default()
        });
        cs.stages.push(StageDef {
            name: "S3".into(),
            elements_off: vec!["G1".into()],
            ..Default::default()
        });
        use MemberStageState as S;
        assert_eq!(member_stage_states(&cs, &m, 0), vec![S::Active, S::Unborn]);
        assert_eq!(member_stage_states(&cs, &m, 1), vec![S::Active, S::New]);
        assert_eq!(member_stage_states(&cs, &m, 2), vec![S::Removed, S::Active]);
        let opts = CsViewOptions::default();
        let (styled, hidden) = inactive_display_sets(&m, &member_stage_states(&cs, &m, 0), &opts);
        assert_eq!((styled, hidden), (vec![m2], vec![]));
        let no_unborn = CsViewOptions {
            show_unborn: false,
            ..opts
        };
        let (styled, hidden) =
            inactive_display_sets(&m, &member_stage_states(&cs, &m, 0), &no_unborn);
        assert_eq!((styled, hidden), (vec![], vec![m2]));
        // Removed members follow the style even without unborn display.
        let (styled, _) = inactive_display_sets(&m, &member_stage_states(&cs, &m, 2), &no_unborn);
        assert_eq!(styled, vec![m1]);
        let hide = CsViewOptions {
            inactive_style: InactiveStyle::Hide,
            ..opts
        };
        let (styled, hidden) = inactive_display_sets(&m, &member_stage_states(&cs, &m, 2), &hide);
        assert_eq!((styled, hidden), (vec![], vec![m1]));
    }

    #[test]
    fn timeline_is_steps_when_solved_and_stages_otherwise() {
        let m = staged();
        let cs = m.construction();
        let pre = timeline(cs, None);
        assert_eq!(pre.len(), cs.stages.len());
        assert!(
            pre.iter()
                .all(|e| e.time.is_none() && e.result_step.is_none())
        );
        let r = m.run_stages().unwrap().unwrap();
        let t = timeline(cs, Some(&r));
        assert_eq!(t.len(), r.n_steps());
        assert!(t.windows(2).all(|w| w[0].time <= w[1].time));
        assert_eq!(step_index(t.len(), 0, -1), 0);
        assert_eq!(step_index(t.len(), t.len() - 1, 5), t.len() - 1);
        assert!(timeline_label(cs, &t[0]).contains("t = "));
    }

    #[test]
    fn stage_display_total_is_the_dialog_step_result_and_increments_add_up() {
        let m = staged();
        let r = m.run_stages().unwrap().unwrap();
        let n = r.n_steps();
        assert!(n > 2);
        for s in [0, n / 2, n - 1] {
            let a = stage_step_display(&r, s, StageResultSource::Total).unwrap();
            let b = r.step_result(s).unwrap();
            assert_eq!(a.displacements, b.displacements);
            assert_eq!(a.member_end_forces, b.member_end_forces);
            assert_eq!(a.reactions, b.reactions);
        }
        let fin = stage_step_display(&r, 0, StageResultSource::Final).unwrap();
        assert_eq!(
            fin.displacements,
            r.step_result(n - 1).unwrap().displacements
        );
        // Σ increments = total (to rounding).
        let mut sum = vec![0.0; r.step_result(0).unwrap().displacements.len()];
        for s in 0..n {
            let inc = stage_step_display(&r, s, StageResultSource::Increment).unwrap();
            for (a, b) in sum.iter_mut().zip(&inc.displacements) {
                *a += b;
            }
        }
        let tot = r.step_result(n - 1).unwrap().displacements;
        let scale = tot.iter().fold(0.0f64, |a, v| a.max(v.abs())).max(1e-30);
        for (a, b) in sum.iter().zip(&tot) {
            assert!((a - b).abs() <= 1e-9 * scale, "{a} vs {b}");
        }
    }

    #[test]
    fn locked_legend_keeps_ticks_across_cases() {
        let mut s = LegendSettings::default();
        // Automatic: ticks follow each case.
        let (l1, h1) = s.range(0.0, 0.0371);
        let (l2, h2) = s.range(0.0, 0.112);
        assert_ne!(s.ticks(l1, h1), s.ticks(l2, h2));
        // Locked at case 1: identical ticks for case 2.
        s.lock_at(l1, h1);
        let (a, b) = s.range(0.0, 0.112);
        assert_eq!((a, b), (l1, h1));
        assert_eq!(s.ticks(a, b), s.ticks(l1, h1));
    }

    #[test]
    fn legend_divisions_symmetry_and_out_of_range() {
        let s = LegendSettings {
            auto_divisions: false,
            divisions: 5,
            ..Default::default()
        };
        assert_eq!(s.ticks(0.0, 10.0), vec![0.0, 2.0, 4.0, 6.0, 8.0, 10.0]);
        // Banded colour parameter: one colour per division.
        assert_eq!(s.colour_t(0.1, 0.0, 10.0), Ok(0.1));
        assert_eq!(s.colour_t(1.9, 0.0, 10.0), Ok(0.1));
        assert_eq!(s.colour_t(10.0, 0.0, 10.0), Ok(0.9));
        let sym = LegendSettings {
            symmetric: true,
            ..Default::default()
        };
        assert_eq!(sym.range(-3.0, 5.0), (-5.0, 5.0));
        let man = LegendSettings {
            manual: true,
            min: -1.0,
            max: 2.0,
            out_of_range: OutOfRange::Grey,
            ..Default::default()
        };
        assert_eq!(man.range(-9.0, 9.0), (-1.0, 2.0));
        assert_eq!(man.colour_t(3.0, -1.0, 2.0), Err([128, 128, 128]));
        // B1a: NaN (no value) is grey, never the low-end colour.
        assert_eq!(man.colour_t(f64::NAN, -1.0, 2.0), Err([128, 128, 128]));
        assert_eq!(man.colour_t(2.0, -1.0, 2.0), Ok(1.0));
        let clamp = LegendSettings {
            out_of_range: OutOfRange::Clamp,
            ..man
        };
        assert_eq!(clamp.colour_t(3.0, -1.0, 2.0), Ok(1.0));
        // Invalid manual range falls back to automatic.
        let bad = LegendSettings {
            manual: true,
            min: 2.0,
            max: 1.0,
            ..Default::default()
        };
        assert_eq!(bad.range(0.0, 4.0), (0.0, 4.0));
        assert_eq!(nice_ticks(-5.0, 5.0, 4), vec![-5.0, -2.5, 0.0, 2.5, 5.0]);
        assert_eq!(
            nice_ticks(0.0, 10.0, 5),
            vec![0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
        );
    }

    /// PP1: vertical is the default orientation, on the right; the
    /// stacked second legend starts below the first frame (no overlap),
    /// horizontal keeps the legacy left / right anchoring, and length /
    /// offsets clamp to the GUI ranges.
    #[test]
    fn legend_vertical_default_and_stacking() {
        let v = LegendSettings::default();
        assert_eq!(v.orientation, LegendOrientation::Vertical);
        let (vw, vh) = (1000.0f32, 700.0f32);
        let (x, y) = v.frame_origin(vw, vh, true, 0.0);
        let (w, h) = v.frame_size();
        assert!(
            (x + w - (vw - 24.0)).abs() < 1e-4,
            "right anchored: {x}+{w}"
        );
        assert_eq!(y, 16.0);
        assert!(h > w, "vertical frame is tall: {w}x{h}");
        // Stacked displacement legend below the plate legend.
        let stack = legend_stack_offset(&v);
        let (_, y2) = v.frame_origin(vw, vh, true, stack);
        assert!(y2 >= y + h, "stacked frame overlaps: {y2} < {} + {h}", y);
        // Horizontal: no stacking, legacy height, left anchoring works.
        let hz = LegendSettings {
            orientation: LegendOrientation::Horizontal,
            ..v
        };
        assert_eq!(legend_stack_offset(&hz), 0.0);
        assert_eq!(hz.frame_size().1, LEGEND_HORIZONTAL_H);
        assert_eq!(hz.frame_origin(vw, vh, false, 0.0), (24.0, 16.0));
        // Length / offsets clamp; non-finite falls back to defaults.
        let wild = LegendSettings {
            length_px: 9999.0,
            offset_x: -5.0,
            offset_y: f32::NAN,
            ..v
        };
        assert_eq!(wild.length(), *LEGEND_LENGTH_PX.end());
        assert_eq!(wild.offsets(), (0.0, 16.0));
        // A frame taller than the viewport clamps to the top.
        let (_, y3) = v.frame_origin(300.0, 200.0, true, 500.0);
        assert_eq!(y3, 0.0);
    }

    #[test]
    fn post_viz_defaults_and_sanitise() {
        let d = PostVizSettings::default();
        assert!(d.is_default() && d.contour_lines && d.extrema_markers);
        let bad = PostVizSettings {
            contour_levels: 0,
            contour_width: f32::INFINITY,
            probe_samples: 10000,
            section_samples: 1,
            ..d
        }
        .sanitised();
        assert_eq!(bad.contour_levels, 1);
        assert_eq!(bad.contour_width, d.contour_width);
        assert_eq!(bad.probe_samples, 201);
        assert_eq!(bad.section_samples, 5);
    }
}
