//! Reinforcement section drawings (PP3b, 2026-12): bar-selection
//! derivation from design areas + beam/column rectangular-section
//! DXF (one member per section, grid layout on one sheet).
//!
//! The GB 50010 design results carry areas (`required.as_bot/as_top`,
//! provided `as_bot/as_top`), not bar counts — so the drawing first
//! derives a **suggested selection (partial)**: preferred diameter
//! (GUI-editable, beam 20 / column 22 by default), count rounded up
//! so provided ≥ required, single/double row by clear-spacing check,
//! automatic diameter step-up when the rows cannot fit.  Every
//! number stays labelled a suggestion with its utilisation; nothing
//! here writes back into the design parameters.
//!
//! DXF is an R12 subset in **millimetres** (`$INSUNITS` 4) with
//! `OUTLINE / REBAR / STIRRUP / TEXT / DIM / LEGEND` layers.  The
//! writer gains `CIRCLE` (longitudinal bars) and `TEXT` entities;
//! annotation text is English codes + a legend block because R12
//! Chinese text needs an SHX font reference and garbles in AutoCAD
//! installs without it (scope decision 8) — the Chinese explanation
//! goes into the companion Markdown list.  Dimension lines are
//! hand-drawn `LINE` + `TEXT` (no `DIMENSION` entity).
//!
//! Scope: beam/column **rectangular** sections only.  Tee / I /
//! circular sections, plates and plan reinforcement layouts are
//! skipped and counted with reasons, never silently.

use design_codes::gb50010::ShapeKind;
use serde::{Deserialize, Serialize};

use crate::concrete_design::{ConcreteResults, member_params, resolve_materials, section_of};
use crate::edit_model::EditModel;

/// Standard longitudinal diameters (mm) the step-up walks through.
pub const STANDARD_DIAS: [f64; 11] = [
    12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 32.0, 36.0, 40.0,
];

/// GUI-editable settings (persisted in `views.report.rebar`, not
/// written at defaults).  All values are drawing suggestions —
/// partial, not code values.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RebarDrawingSettings {
    /// Preferred longitudinal diameter for beams (mm).
    pub beam_dia: f64,
    /// Preferred longitudinal diameter for columns (mm).
    pub column_dia: f64,
    /// Minimum clear spacing between bars in a row (mm).
    pub min_clear_mm: f64,
    /// Clear vertical gap between bar rows (mm).
    pub row_gap_mm: f64,
    /// Maximum bar rows per face.
    pub max_rows: u32,
    /// Step the diameter up when the preferred one cannot fit.
    pub auto_upsize: bool,
    /// Prefer design-mode required As over provided As when results
    /// are available.
    pub use_required: bool,
    /// Sections per row on the DXF sheet.
    pub grid_columns: u32,
    /// Annotation text height (mm on the sheet).
    pub text_height_mm: f64,
}

impl Default for RebarDrawingSettings {
    fn default() -> Self {
        Self {
            beam_dia: 20.0,
            column_dia: 22.0,
            min_clear_mm: 25.0,
            row_gap_mm: 25.0,
            max_rows: 3,
            auto_upsize: true,
            use_required: true,
            grid_columns: 4,
            text_height_mm: 60.0,
        }
    }
}

impl RebarDrawingSettings {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }

    /// Clamp hand-edited values into sane ranges (non-finite falls
    /// back to the default of that field).
    pub fn sanitized(mut self) -> Self {
        let d = Self::default();
        let fix = |v: f64, def: f64, lo: f64, hi: f64| {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };
        self.beam_dia = fix(self.beam_dia, d.beam_dia, 8.0, 40.0);
        self.column_dia = fix(self.column_dia, d.column_dia, 8.0, 40.0);
        self.min_clear_mm = fix(self.min_clear_mm, d.min_clear_mm, 10.0, 100.0);
        self.row_gap_mm = fix(self.row_gap_mm, d.row_gap_mm, 10.0, 100.0);
        self.max_rows = self.max_rows.clamp(1, 6);
        self.grid_columns = self.grid_columns.clamp(1, 12);
        self.text_height_mm = fix(self.text_height_mm, d.text_height_mm, 20.0, 300.0);
        self
    }
}

/// One derived bar selection for one face.
#[derive(Debug, Clone, PartialEq)]
pub struct BarSelection {
    pub dia: f64,
    pub count: usize,
    /// Bars per row, outermost row first.
    pub rows: Vec<usize>,
    pub required_area: f64,
    pub provided_area: f64,
    /// required / provided (≤ 1 when the suggestion covers As).
    pub utilisation: f64,
    /// Smallest clear spacing in the fullest row (mm); `f64::INFINITY`
    /// for a single bar.
    pub clear_spacing_mm: f64,
    /// False when even the largest diameter / row cap cannot fit the
    /// count — the drawing still shows the best effort, flagged.
    pub fits: bool,
    /// Diameter was stepped up from the preferred one.
    pub upsized: bool,
}

impl BarSelection {
    /// Drawing code, e.g. `4D20` or `6D25(2 rows)`.
    pub fn code(&self) -> String {
        if self.rows.len() > 1 {
            format!("{}D{:.0}({} rows)", self.count, self.dia, self.rows.len())
        } else {
            format!("{}D{:.0}", self.count, self.dia)
        }
    }
}

fn bar_area(dia: f64) -> f64 {
    std::f64::consts::PI * dia * dia / 4.0
}

/// Bars that fit in one row of width `b` (mm) with the given edge
/// distance (cover + stirrup + dia/2) and minimum clear spacing.
fn row_capacity(b: f64, edge: f64, dia: f64, min_clear: f64) -> usize {
    let span = b - 2.0 * edge; // centre-to-centre span available
    if span < 0.0 {
        return 0;
    }
    // n bars need (n-1)*(dia+clear) <= span.
    ((span / (dia + min_clear)).floor() as usize + 1).max(1)
}

/// Clear spacing of `n` bars spread over the centre span.
fn clear_spacing(b: f64, edge: f64, dia: f64, n: usize) -> f64 {
    if n <= 1 {
        return f64::INFINITY;
    }
    let span = b - 2.0 * edge;
    span / (n - 1) as f64 - dia
}

/// Distribute `count` bars over rows of at most `cap`, outermost
/// row fullest (bottom-heavy for a beam soffit).
fn distribute(count: usize, cap: usize) -> Vec<usize> {
    let cap = cap.max(1);
    let mut rows = Vec::new();
    let mut left = count;
    while left > 0 {
        let take = left.min(cap);
        rows.push(take);
        left -= take;
    }
    rows
}

/// Derive a suggested selection covering `required` (mm²) on a face
/// of width `b` (mm).  `edge_base` is cover + stirrup diameter; the
/// bar radius is added per diameter.  `min_count` is the detailing
/// floor (2 for a beam face, 3 for a column face incl. corners).
pub fn select_bars(
    required: f64,
    b: f64,
    edge_base: f64,
    preferred_dia: f64,
    min_count: usize,
    settings: &RebarDrawingSettings,
) -> BarSelection {
    let s = settings.clone().sanitized();
    let mut dias: Vec<f64> = vec![preferred_dia];
    if s.auto_upsize {
        dias.extend(
            STANDARD_DIAS
                .iter()
                .copied()
                .filter(|d| *d > preferred_dia + 1e-9),
        );
    }
    let mut best: Option<BarSelection> = None;
    for dia in dias {
        let count = ((required.max(0.0) / bar_area(dia)).ceil() as usize).max(min_count);
        let edge = edge_base + dia / 2.0;
        let cap = row_capacity(b, edge, dia, s.min_clear_mm);
        let rows = distribute(count, cap);
        let fits = cap > 0 && rows.len() <= s.max_rows as usize;
        let provided = count as f64 * bar_area(dia);
        let fullest = rows.iter().copied().max().unwrap_or(0);
        let sel = BarSelection {
            dia,
            count,
            rows,
            required_area: required.max(0.0),
            provided_area: provided,
            utilisation: if provided > 0.0 {
                required.max(0.0) / provided
            } else {
                0.0
            },
            clear_spacing_mm: clear_spacing(b, edge, dia, fullest),
            fits,
            upsized: dia > preferred_dia + 1e-9,
        };
        if fits {
            return sel;
        }
        best = Some(sel);
    }
    best.expect("at least the preferred diameter is tried")
}

/// Beam vs column (vertical member), for layout + preferred dia.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MemberKind {
    Beam,
    Column,
}

impl MemberKind {
    pub fn label(self) -> &'static str {
        match self {
            MemberKind::Beam => "BEAM",
            MemberKind::Column => "COLUMN",
        }
    }
}

/// One drawn bar: centre in section coordinates (mm, origin at the
/// bottom-left corner), diameter, face tag for the legend.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BarDot {
    pub x: f64,
    pub y: f64,
    pub dia: f64,
    pub face: &'static str,
}

/// One member's reinforcement section, ready to draw / preview.
#[derive(Debug, Clone, PartialEq)]
pub struct RebarSection {
    pub member: u32,
    pub kind: MemberKind,
    pub b: f64,
    pub h: f64,
    pub cover: f64,
    pub stirrup_dia: f64,
    pub stirrup_legs: u32,
    pub stirrup_spacing: f64,
    pub concrete: String,
    pub rebar: String,
    pub stirrup_grade: String,
    pub bottom: BarSelection,
    pub top: BarSelection,
    /// Column side faces (intermediate bars between corners);
    /// `None` for beams.
    pub side: Option<BarSelection>,
    /// Where the areas came from: "required" (design mode) or
    /// "provided".
    pub source: &'static str,
    pub bars: Vec<BarDot>,
    pub warnings: Vec<String>,
}

/// Skipped member + reason (reported, never silent).
#[derive(Debug, Clone, PartialEq)]
pub struct RebarSkip {
    pub member: u32,
    pub reason: String,
}

/// Lay out one face's rows.  `from_bottom` stacks rows upward from
/// the bottom edge, otherwise downward from the top edge.
#[allow(clippy::too_many_arguments)]
fn layout_face(
    sel: &BarSelection,
    b: f64,
    h: f64,
    edge_base: f64,
    row_gap: f64,
    from_bottom: bool,
    face: &'static str,
    out: &mut Vec<BarDot>,
) {
    let edge = edge_base + sel.dia / 2.0;
    for (r, &n) in sel.rows.iter().enumerate() {
        let dy = edge + r as f64 * (sel.dia + row_gap);
        let y = if from_bottom { dy } else { h - dy };
        for i in 0..n {
            let x = if n == 1 {
                b / 2.0
            } else {
                edge + (b - 2.0 * edge) * i as f64 / (n - 1) as f64
            };
            out.push(BarDot {
                x,
                y,
                dia: sel.dia,
                face,
            });
        }
    }
}

/// Build the drawable sections of a model.  `results` (when the RC
/// design has run) supplies design-mode required areas; otherwise
/// the provided areas from the member parameters are drawn.
pub fn build_sections(
    model: &EditModel,
    results: Option<&ConcreteResults>,
    settings: &RebarDrawingSettings,
) -> (Vec<RebarSection>, Vec<RebarSkip>) {
    let s = settings.clone().sanitized();
    let data = &model.loads().concrete;
    let mut sections = Vec::new();
    let mut skipped = Vec::new();
    for m in model.members() {
        let p = data.param_for(m.id.0);
        if p.exclude {
            skipped.push(RebarSkip {
                member: m.id.0,
                reason: "excluded from RC design".into(),
            });
            continue;
        }
        let Some(sec) = section_of(model, m, &p) else {
            skipped.push(RebarSkip {
                member: m.id.0,
                reason: "no usable section values".into(),
            });
            continue;
        };
        if sec.kind != ShapeKind::Rect {
            skipped.push(RebarSkip {
                member: m.id.0,
                reason: format!("{} section (rectangular only)", sec.kind.label()),
            });
            continue;
        }
        let Some(res) = resolve_materials(model, data, m, &p) else {
            skipped.push(RebarSkip {
                member: m.id.0,
                reason: "non-concrete material".into(),
            });
            continue;
        };
        let len_m = model.member_length(m.id).unwrap_or(0.0);
        let par = member_params(data, &p, &sec, len_m.max(0.01));
        let cover = par.cover;
        let stirrup_dia = if p.stirrup_dia > 0.0 {
            p.stirrup_dia
        } else {
            data.stirrup_dia
        };
        let legs = if p.stirrup_legs > 0 {
            p.stirrup_legs
        } else {
            data.stirrup_legs
        };
        let spacing = if p.stirrup_spacing > 0.0 {
            p.stirrup_spacing
        } else {
            data.stirrup_spacing
        };
        // Column = member axis dominantly vertical.
        let kind = match (model.node(m.node_i), model.node(m.node_j)) {
            (Some(a), Some(bn)) => {
                let (dx, dy, dz) = (bn.x - a.x, bn.y - a.y, bn.z - a.z);
                if dz.abs() >= dx.abs().max(dy.abs()) && dz.abs() > 1e-9 {
                    MemberKind::Column
                } else {
                    MemberKind::Beam
                }
            }
            _ => MemberKind::Beam,
        };
        // Areas: design-mode required when available and requested.
        let summary = results.and_then(|r| r.members.iter().find(|x| x.member == m.id.0));
        let (as_bot, as_top, source) = match summary {
            Some(sm)
                if s.use_required
                    && sm.design_mode
                    && !sm.required.insufficient
                    && (sm.required.as_bot > 0.0 || sm.required.as_top > 0.0) =>
            {
                (
                    if sm.required.as_bot > 0.0 {
                        sm.required.as_bot
                    } else {
                        par.as_bot
                    },
                    if sm.required.as_top > 0.0 {
                        sm.required.as_top
                    } else {
                        par.as_top
                    },
                    "required",
                )
            }
            _ => (par.as_bot, par.as_top, "provided"),
        };
        let edge_base = cover + stirrup_dia;
        let mut warnings = Vec::new();
        let (bottom, top, side) = match kind {
            MemberKind::Beam => (
                select_bars(as_bot, sec.b, edge_base, s.beam_dia, 2, &s),
                select_bars(as_top, sec.b, edge_base, s.beam_dia, 2, &s),
                None,
            ),
            MemberKind::Column => {
                // Symmetric faces: govern by the larger of bot/top;
                // side faces from as_side (0 = same as the faces).
                let face_as = as_bot.max(as_top);
                let side_as = if p.as_side > 0.0 { p.as_side } else { face_as };
                let face = select_bars(face_as, sec.b, edge_base, s.column_dia, 3, &s);
                let side_sel = select_bars(side_as, sec.h, edge_base, s.column_dia, 3, &s);
                (face.clone(), face, Some(side_sel))
            }
        };
        for (name, sel) in [("bottom", &bottom), ("top", &top)] {
            if !sel.fits {
                warnings.push(format!(
                    "{name} {} does not fit in {} row(s) at min clear {:.0} mm — enlarge the section or diameter",
                    sel.code(),
                    s.max_rows,
                    s.min_clear_mm
                ));
            } else if sel.upsized {
                warnings.push(format!(
                    "{name} diameter stepped up to D{:.0} to fit",
                    sel.dia
                ));
            }
        }
        let mut bars = Vec::new();
        layout_face(
            &bottom,
            sec.b,
            sec.h,
            edge_base,
            s.row_gap_mm,
            true,
            "BOT",
            &mut bars,
        );
        layout_face(
            &top,
            sec.b,
            sec.h,
            edge_base,
            s.row_gap_mm,
            false,
            "TOP",
            &mut bars,
        );
        if let Some(side_sel) = &side {
            // Intermediate side bars between the corner bars of the
            // outermost top/bottom rows.
            let edge = edge_base + side_sel.dia / 2.0;
            let inner = side_sel.count.saturating_sub(2);
            for i in 0..inner {
                let y = edge + (sec.h - 2.0 * edge) * (i + 1) as f64 / (inner + 1) as f64;
                bars.push(BarDot {
                    x: edge,
                    y,
                    dia: side_sel.dia,
                    face: "SIDE",
                });
                bars.push(BarDot {
                    x: sec.b - edge,
                    y,
                    dia: side_sel.dia,
                    face: "SIDE",
                });
            }
            if !side_sel.fits {
                warnings.push(format!(
                    "side {} does not fit at min clear {:.0} mm",
                    side_sel.code(),
                    s.min_clear_mm
                ));
            }
        }
        sections.push(RebarSection {
            member: m.id.0,
            kind,
            b: sec.b,
            h: sec.h,
            cover,
            stirrup_dia,
            stirrup_legs: legs,
            stirrup_spacing: spacing,
            concrete: res.concrete,
            rebar: res.rebar,
            stirrup_grade: res.stirrup,
            bottom,
            top,
            side,
            source,
            bars,
            warnings,
        });
    }
    (sections, skipped)
}

// ── DXF writer (R12 subset, mm) ──────────────────────────────────────

fn pair(out: &mut String, code: i32, value: &str) {
    out.push_str(&format!("{code:3}\n{value}\n"));
}

fn num(v: f64) -> String {
    format!("{v:.4}")
}

fn line(out: &mut String, layer: &str, a: (f64, f64), b: (f64, f64)) {
    pair(out, 0, "LINE");
    pair(out, 8, layer);
    pair(out, 10, &num(a.0));
    pair(out, 20, &num(a.1));
    pair(out, 30, "0");
    pair(out, 11, &num(b.0));
    pair(out, 21, &num(b.1));
    pair(out, 31, "0");
}

fn rect(out: &mut String, layer: &str, x: f64, y: f64, w: f64, h: f64) {
    line(out, layer, (x, y), (x + w, y));
    line(out, layer, (x + w, y), (x + w, y + h));
    line(out, layer, (x + w, y + h), (x, y + h));
    line(out, layer, (x, y + h), (x, y));
}

fn circle(out: &mut String, layer: &str, c: (f64, f64), r: f64) {
    pair(out, 0, "CIRCLE");
    pair(out, 8, layer);
    pair(out, 10, &num(c.0));
    pair(out, 20, &num(c.1));
    pair(out, 30, "0");
    pair(out, 40, &num(r));
}

/// TEXT entity (R12): insertion point, height, string, style.
fn text(out: &mut String, layer: &str, at: (f64, f64), height: f64, s: &str) {
    pair(out, 0, "TEXT");
    pair(out, 8, layer);
    pair(out, 10, &num(at.0));
    pair(out, 20, &num(at.1));
    pair(out, 30, "0");
    pair(out, 40, &num(height));
    pair(out, 1, s);
    pair(out, 7, "STANDARD");
}

/// Hand-drawn dimension line with end ticks and a centred label.
fn dim_h(out: &mut String, x0: f64, x1: f64, y: f64, label: &str, th: f64) {
    line(out, "DIM", (x0, y), (x1, y));
    let t = th * 0.6;
    line(
        out,
        "DIM",
        (x0 - t * 0.5, y - t * 0.5),
        (x0 + t * 0.5, y + t * 0.5),
    );
    line(
        out,
        "DIM",
        (x1 - t * 0.5, y - t * 0.5),
        (x1 + t * 0.5, y + t * 0.5),
    );
    text(
        out,
        "DIM",
        ((x0 + x1) / 2.0 - th * 1.2, y + th * 0.25),
        th,
        label,
    );
}

fn dim_v(out: &mut String, y0: f64, y1: f64, x: f64, label: &str, th: f64) {
    line(out, "DIM", (x, y0), (x, y1));
    let t = th * 0.6;
    line(
        out,
        "DIM",
        (x - t * 0.5, y0 - t * 0.5),
        (x + t * 0.5, y0 + t * 0.5),
    );
    line(
        out,
        "DIM",
        (x - t * 0.5, y1 - t * 0.5),
        (x + t * 0.5, y1 + t * 0.5),
    );
    text(out, "DIM", (x + th * 0.25, (y0 + y1) / 2.0), th, label);
}

/// Export all sections as one DXF sheet (grid layout, mm).
/// Annotation is English codes + legend (no SHX-dependent text).
pub fn export_rebar_dxf(
    sections: &[RebarSection],
    skipped: &[RebarSkip],
    settings: &RebarDrawingSettings,
    title: &str,
) -> String {
    let s = settings.clone().sanitized();
    let th = s.text_height_mm;
    let mut out = String::new();
    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "HEADER");
    pair(&mut out, 9, "$ACADVER");
    pair(&mut out, 1, "AC1009");
    pair(&mut out, 9, "$INSUNITS");
    pair(&mut out, 70, "4"); // millimetres
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "TABLES");
    pair(&mut out, 0, "TABLE");
    pair(&mut out, 2, "LAYER");
    let layers = [
        ("OUTLINE", 7),
        ("REBAR", 1),
        ("STIRRUP", 3),
        ("TEXT", 7),
        ("DIM", 8),
        ("LEGEND", 2),
    ];
    pair(&mut out, 70, &layers.len().to_string());
    for (name, colour) in layers {
        pair(&mut out, 0, "LAYER");
        pair(&mut out, 2, name);
        pair(&mut out, 70, "0");
        pair(&mut out, 62, &colour.to_string());
        pair(&mut out, 6, "CONTINUOUS");
    }
    pair(&mut out, 0, "ENDTAB");
    pair(&mut out, 0, "ENDSEC");

    pair(&mut out, 0, "SECTION");
    pair(&mut out, 2, "ENTITIES");

    // Legend block above the grid.
    let max_b = sections.iter().map(|x| x.b).fold(300.0f64, f64::max);
    let max_h = sections.iter().map(|x| x.h).fold(300.0f64, f64::max);
    // Annotation lines run ~40 characters; keep cells wide enough
    // that neighbouring columns' text never overlaps.
    let cell_w = (max_b + th * 14.0).max(th * 27.0);
    let cell_h = max_h + th * 12.0;
    let cols = s.grid_columns.max(1) as usize;
    let rows = sections.len().div_ceil(cols).max(1);
    let legend_y = rows as f64 * cell_h + th * 2.0;
    let legend = [
        format!("REINFORCEMENT SECTIONS - {title}"),
        "Suggested bar selection (partial): count rounded up from design As,".into(),
        "provided >= required, clear spacing checked. Verify before construction.".into(),
        "BOT/TOP = bottom/top face, SIDE = column side face, D = bar diameter (mm),".into(),
        "STIR = stirrup dia@spacing(legs), util = required/provided, units mm.".into(),
        format!(
            "Sections drawn: {}   Skipped: {} (see companion .md list)",
            sections.len(),
            skipped.len()
        ),
    ];
    for (i, l) in legend.iter().enumerate() {
        let h = if i == 0 { th * 1.6 } else { th };
        text(
            &mut out,
            "LEGEND",
            (0.0, legend_y + (legend.len() - i) as f64 * th * 1.8),
            h,
            l,
        );
    }

    for (idx, sec) in sections.iter().enumerate() {
        let col = idx % cols;
        let row = idx / cols;
        // Top row first on the sheet.
        let ox = col as f64 * cell_w + th * 4.0;
        let oy = (rows - 1 - row) as f64 * cell_h + th * 6.0;
        rect(&mut out, "OUTLINE", ox, oy, sec.b, sec.h);
        let c = sec.cover;
        rect(
            &mut out,
            "STIRRUP",
            ox + c,
            oy + c,
            (sec.b - 2.0 * c).max(0.0),
            (sec.h - 2.0 * c).max(0.0),
        );
        for bar in &sec.bars {
            circle(&mut out, "REBAR", (ox + bar.x, oy + bar.y), bar.dia / 2.0);
        }
        dim_h(
            &mut out,
            ox,
            ox + sec.b,
            oy - th * 1.6,
            &format!("{:.0}", sec.b),
            th,
        );
        dim_v(
            &mut out,
            oy,
            oy + sec.h,
            ox + sec.b + th * 1.6,
            &format!("{:.0}", sec.h),
            th,
        );
        let mut lines = vec![
            format!(
                "M{} {} {:.0}x{:.0} {} {}",
                sec.member,
                sec.kind.label(),
                sec.b,
                sec.h,
                sec.concrete,
                sec.rebar
            ),
            format!(
                "BOT {} As={:.0} req={:.0} util={:.2}",
                sec.bottom.code(),
                sec.bottom.provided_area,
                sec.bottom.required_area,
                sec.bottom.utilisation
            ),
            format!(
                "TOP {} As={:.0} req={:.0} util={:.2}",
                sec.top.code(),
                sec.top.provided_area,
                sec.top.required_area,
                sec.top.utilisation
            ),
        ];
        if let Some(side) = &sec.side {
            lines.push(format!(
                "SIDE {} As={:.0} req={:.0} util={:.2}",
                side.code(),
                side.provided_area,
                side.required_area,
                side.utilisation
            ));
        }
        lines.push(format!(
            "STIR D{:.0}@{:.0}({}) {} cover={:.0} src={}",
            sec.stirrup_dia,
            sec.stirrup_spacing,
            sec.stirrup_legs,
            sec.stirrup_grade,
            sec.cover,
            sec.source
        ));
        if !sec.bottom.fits || !sec.top.fits {
            lines.push("WARNING: selection does not fit - see .md list".into());
        }
        for (i, l) in lines.iter().enumerate() {
            text(
                &mut out,
                "TEXT",
                (ox - th * 2.0, oy - th * (3.4 + i as f64 * 1.7)),
                th,
                l,
            );
        }
    }

    pair(&mut out, 0, "ENDSEC");
    pair(&mut out, 0, "EOF");
    out
}

/// Companion Markdown list (Chinese explanation + every selection +
/// skipped members with reasons).
pub fn export_rebar_markdown(
    sections: &[RebarSection],
    skipped: &[RebarSkip],
    settings: &RebarDrawingSettings,
    title: &str,
) -> String {
    let s = settings.clone().sanitized();
    let mut out = String::new();
    out.push_str(&format!("# 配筋剖面清单 — {title}\n\n"));
    out.push_str(&format!(
        "建议选筋（partial）：按首选直径（梁 D{:.0} / 柱 D{:.0}，GUI 可编辑）由设计面积 As \
         向上取整根数，实配 ≥ 所需；净距 ≥ {:.0} mm 校核，不足自动双排/多排（上限 {} 排）\
         或加大直径。DXF 标注为英文代码 + 图例（避 R12 中文 SHX 乱码），本清单为中文说明。\
         施工前须复核。\n\n",
        s.beam_dia, s.column_dia, s.min_clear_mm, s.max_rows
    ));
    out.push_str("| 构件 | 类型 | 截面 b×h (mm) | 混凝土/纵筋 | 底筋 BOT | 顶筋 TOP | 侧筋 SIDE | 箍筋 | 来源 |\n");
    out.push_str("|---|---|---|---|---|---|---|---|---|\n");
    for sec in sections {
        let fmt_sel = |sel: &BarSelection| {
            format!(
                "{}（实配 {:.0} / 需 {:.0} mm²，利用率 {:.2}，净距 {}）",
                sel.code(),
                sel.provided_area,
                sel.required_area,
                sel.utilisation,
                if sel.clear_spacing_mm.is_finite() {
                    format!("{:.0} mm", sel.clear_spacing_mm)
                } else {
                    "—".into()
                }
            )
        };
        out.push_str(&format!(
            "| M{} | {} | {:.0}×{:.0} | {}/{} | {} | {} | {} | D{:.0}@{:.0}（{} 肢）{}，保护层 {:.0} | {} |\n",
            sec.member,
            match sec.kind {
                MemberKind::Beam => "梁",
                MemberKind::Column => "柱",
            },
            sec.b,
            sec.h,
            sec.concrete,
            sec.rebar,
            fmt_sel(&sec.bottom),
            fmt_sel(&sec.top),
            sec.side.as_ref().map(fmt_sel).unwrap_or_else(|| "—".into()),
            sec.stirrup_dia,
            sec.stirrup_spacing,
            sec.stirrup_legs,
            sec.stirrup_grade,
            sec.cover,
            if sec.source == "required" {
                "设计所需 As"
            } else {
                "已配 As"
            },
        ));
        for w in &sec.warnings {
            out.push_str(&format!("| | ⚠ {w} | | | | | | | |\n"));
        }
    }
    if !skipped.is_empty() {
        out.push_str(&format!("\n## 跳过构件（{}）\n\n", skipped.len()));
        for sk in skipped {
            out.push_str(&format!("- M{}：{}\n", sk.member, sk.reason));
        }
    }
    out.push_str(
        "\n注：仅梁/柱矩形截面剖面；T 形/圆形截面、板配筋、平面配筋图延期。\
         柱为对称配筋（顶/底面取较大 As，侧面取 As,side 或同顶底面），角筋计入顶/底面。\
         选筋未考虑锚固、搭接、最小配筋率复核与构造要求，属建议值（partial）。\n",
    );
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> RebarDrawingSettings {
        RebarDrawingSettings::default()
    }

    #[test]
    fn selection_rounds_up_and_covers() {
        // 4D20 = 1257 mm²; required 1200 in a 300 wide beam, cover 25
        // + stirrup 8: edge 43, span 214, cap = floor(214/45)+1 = 5.
        let sel = select_bars(1200.0, 300.0, 33.0, 20.0, 2, &settings());
        assert_eq!(sel.count, 4);
        assert_eq!(sel.rows, vec![4]);
        assert!(sel.provided_area >= 1200.0);
        assert!(sel.utilisation <= 1.0 && sel.utilisation > 0.9);
        assert!(sel.fits && !sel.upsized);
        // Clear spacing: 214/3 - 20 = 51.3 >= 25.
        assert!((sel.clear_spacing_mm - 51.33).abs() < 0.1);
    }

    #[test]
    fn narrow_section_goes_double_row_then_upsizes() {
        // 200 wide, required 1900: D20 needs 7 bars, cap per row =
        // span 114 / 45 -> 3, rows 3+3+1 = 3 rows fits at max 3.
        let sel = select_bars(1900.0, 200.0, 33.0, 20.0, 2, &settings());
        assert_eq!(sel.count, 7);
        assert_eq!(sel.rows, vec![3, 3, 1]);
        assert!(sel.fits);
        // Cap rows at 2: D20 needs 3 rows -> step up until 2 rows fit.
        let mut s = settings();
        s.max_rows = 2;
        let sel = select_bars(1900.0, 200.0, 33.0, 20.0, 2, &s);
        assert!(sel.fits && sel.upsized && sel.rows.len() <= 2);
        assert!(sel.provided_area >= 1900.0);
        // No upsize + 1 row cap: flagged not fitting, best effort kept.
        s.auto_upsize = false;
        s.max_rows = 1;
        let sel = select_bars(1900.0, 200.0, 33.0, 20.0, 2, &s);
        assert!(!sel.fits && sel.count == 7);
    }

    #[test]
    fn min_count_and_zero_required() {
        let sel = select_bars(0.0, 300.0, 33.0, 20.0, 2, &settings());
        assert_eq!(sel.count, 2);
        assert_eq!(sel.utilisation, 0.0);
        let col = select_bars(100.0, 500.0, 33.0, 22.0, 3, &settings());
        assert_eq!(col.count, 3);
    }

    #[test]
    fn settings_sanitized_and_serde_default() {
        let s: RebarDrawingSettings = serde_json::from_str("{}").unwrap();
        assert!(s.is_default());
        let mut bad = settings();
        bad.beam_dia = f64::NAN;
        bad.max_rows = 99;
        bad.grid_columns = 0;
        let s = bad.sanitized();
        assert_eq!(s.beam_dia, 20.0);
        assert_eq!(s.max_rows, 6);
        assert_eq!(s.grid_columns, 1);
    }

    fn demo_section() -> RebarSection {
        let s = settings();
        let bottom = select_bars(1200.0, 300.0, 33.0, 20.0, 2, &s);
        let top = select_bars(628.0, 300.0, 33.0, 20.0, 2, &s);
        let mut bars = Vec::new();
        layout_face(
            &bottom,
            300.0,
            600.0,
            33.0,
            s.row_gap_mm,
            true,
            "BOT",
            &mut bars,
        );
        layout_face(
            &top,
            300.0,
            600.0,
            33.0,
            s.row_gap_mm,
            false,
            "TOP",
            &mut bars,
        );
        RebarSection {
            member: 7,
            kind: MemberKind::Beam,
            b: 300.0,
            h: 600.0,
            cover: 25.0,
            stirrup_dia: 8.0,
            stirrup_legs: 2,
            stirrup_spacing: 150.0,
            concrete: "C30".into(),
            rebar: "HRB400".into(),
            stirrup_grade: "HPB300".into(),
            bottom,
            top,
            side: None,
            source: "required",
            bars,
            warnings: Vec::new(),
        }
    }

    #[test]
    fn dxf_has_circle_text_layers_and_legend() {
        let sec = demo_section();
        let skipped = vec![RebarSkip {
            member: 9,
            reason: "T-section (rectangular only)".into(),
        }];
        let dxf = export_rebar_dxf(&[sec], &skipped, &settings(), "Demo");
        for needle in [
            "CIRCLE",
            "TEXT",
            "OUTLINE",
            "REBAR",
            "STIRRUP",
            "DIM",
            "LEGEND",
            "M7 BEAM 300x600",
            "BOT 4D20",
            "STIR D8@150(2)",
            "REINFORCEMENT SECTIONS - Demo",
            "Skipped: 1",
        ] {
            assert!(dxf.contains(needle), "missing {needle}");
        }
        // 4 bottom + 2 top circles.
        assert_eq!(dxf.matches("\nCIRCLE\n").count(), 6);
        // No non-ASCII annotation (SHX-safe).
        assert!(dxf.is_ascii());
        assert!(dxf.trim_end().ends_with("EOF"));
    }

    #[test]
    fn markdown_lists_selection_and_skips() {
        let sec = demo_section();
        let skipped = vec![RebarSkip {
            member: 9,
            reason: "non-concrete material".into(),
        }];
        let md = export_rebar_markdown(&[sec], &skipped, &settings(), "Demo");
        assert!(md.contains("配筋剖面清单"));
        assert!(md.contains("4D20"));
        assert!(md.contains("跳过构件（1）"));
        assert!(md.contains("M9"));
        assert!(md.contains("partial"));
    }

    #[test]
    fn layout_positions_inside_section() {
        let sec = demo_section();
        for bar in &sec.bars {
            assert!(bar.x >= bar.dia / 2.0 && bar.x <= sec.b - bar.dia / 2.0);
            assert!(bar.y >= bar.dia / 2.0 && bar.y <= sec.h - bar.dia / 2.0);
        }
        // Bottom row y = cover + stirrup + dia/2 = 43.
        assert!(sec.bars.iter().any(|b| (b.y - 43.0).abs() < 1e-9));
    }
}
