//! Shared plain-data types for the international steel member checks
//! ([`crate::aisc360`] ANSI/AISC 360-22 and [`crate::en1993`]
//! EN 1993-1-1, legacy-rewrite round 3, 2026-12).
//!
//! **Units:** mm, N, MPa (= N/mm²), N·mm.  Axes are named by strength,
//! not by code letter: *major* is the strong axis (AISC x-x, EC3 y-y,
//! member-local y bending), *minor* the weak axis (AISC y-y, EC3 z-z).
//! Axial force `n` is **tension positive**; `v_major` is the shear
//! parallel to the web (strong-axis bending shear).

pub use crate::gb50017::{PlateDims, ShapeKind};

/// Section properties in mm units, major/minor axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberSection {
    pub kind: ShapeKind,
    pub dims: PlateDims,
    /// Gross area Ag (mm²).
    pub a: f64,
    /// Net area An (mm²); = a when no holes.
    pub a_net: f64,
    /// Second moments: major (strong) / minor (weak), mm⁴.
    pub i_major: f64,
    pub i_minor: f64,
    /// Elastic section moduli S (mm³).
    pub s_major: f64,
    pub s_minor: f64,
    /// Plastic section moduli Z (mm³); 0 = unknown (elastic fallback).
    pub z_major: f64,
    pub z_minor: f64,
    /// Torsion constant J (mm⁴); 0 = unknown.
    pub j: f64,
    /// Warping constant Cw / Iw (mm⁶); 0 = unknown / closed section.
    pub cw: f64,
    /// Shear areas for web-parallel / flange-parallel shear (mm²);
    /// 0 = unknown (the code modules estimate from the plate dims).
    pub aw_major: f64,
    pub aw_minor: f64,
    /// Hot-rolled (true) or welded / built-up (false).
    pub rolled: bool,
}

impl MemberSection {
    pub fn r_major(&self) -> f64 {
        (self.i_major / self.a).sqrt()
    }
    pub fn r_minor(&self) -> f64 {
        (self.i_minor / self.a).sqrt()
    }
    /// Plastic modulus with elastic fallback.
    pub fn z_or_s_major(&self) -> f64 {
        if self.z_major > 0.0 {
            self.z_major
        } else {
            self.s_major
        }
    }
    pub fn z_or_s_minor(&self) -> f64 {
        if self.z_minor > 0.0 {
            self.z_minor
        } else {
            self.s_minor
        }
    }
}

/// Internal forces at one design position (N tension +, moments N·mm).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MemberForces {
    pub n: f64,
    pub m_major: f64,
    pub m_minor: f64,
    /// Web-parallel shear (strong-axis bending).
    pub v_major: f64,
    /// Flange-parallel shear (weak-axis bending).
    pub v_minor: f64,
}

/// One check outcome.  `kind` is a stable id (`"aisc.ltb"`,
/// `"ec3.buckling"`), `label` the English display name, `clause` the
/// code reference as verified (never invented), `group` the viewport
/// colour-map group.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberCheck {
    pub kind: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub group: u8,
    /// Demand / capacity ratio (≤ 1 passes).
    pub ratio: f64,
    /// Demand (N, N·mm, MPa or slenderness, per check).
    pub demand: f64,
    /// Capacity in the same unit as `demand`.
    pub capacity: f64,
    /// Key intermediate values for the report, `(symbol, value)`.
    pub detail: Vec<(&'static str, f64)>,
}

impl MemberCheck {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
    pub(crate) fn new(
        kind: &'static str,
        label: &'static str,
        clause: &'static str,
        group: u8,
        demand: f64,
        capacity: f64,
        detail: Vec<(&'static str, f64)>,
    ) -> Self {
        let ratio = if capacity > 0.0 {
            demand.abs() / capacity
        } else if demand == 0.0 {
            0.0
        } else {
            f64::INFINITY
        };
        Self {
            kind,
            label,
            clause,
            group,
            ratio,
            demand: demand.abs(),
            capacity,
            detail,
        }
    }
    /// Ratio-form check (interaction equations): demand = the
    /// interaction value, capacity = 1.
    pub(crate) fn interaction(
        kind: &'static str,
        label: &'static str,
        clause: &'static str,
        group: u8,
        value: f64,
        detail: Vec<(&'static str, f64)>,
    ) -> Self {
        Self::new(kind, label, clause, group, value, 1.0, detail)
    }
}

/// Result of checking one member under one force set.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberCheckResult {
    /// Section class label of the code (`"compact"`, `"Class 2"`, …).
    pub class_label: String,
    pub checks: Vec<MemberCheck>,
    pub warnings: Vec<&'static str>,
}

impl MemberCheckResult {
    pub fn governing(&self) -> Option<&MemberCheck> {
        self.checks
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
    }
}

// ── Plastic section modulus from plate rectangles ────────────────────────

/// One rectangle of a plate-built section: width × height, centre at
/// (cx, cy) in section coordinates (x = width direction, y = depth).
#[derive(Debug, Clone, Copy)]
pub struct Rect {
    pub w: f64,
    pub h: f64,
    pub cx: f64,
    pub cy: f64,
}

/// Plastic section modulus about the horizontal centroidal axis
/// (strong-axis bending of a section of depth along y): first moment of
/// the areas above/below the plastic neutral axis (equal-area axis,
/// found by bisection).  Exact for rectangle assemblies.
pub fn plastic_modulus_y(rects: &[Rect]) -> f64 {
    plastic_modulus(rects, true)
}

/// Plastic modulus about the vertical centroidal axis.
pub fn plastic_modulus_x(rects: &[Rect]) -> f64 {
    plastic_modulus(rects, false)
}

fn plastic_modulus(rects: &[Rect], about_y_depth: bool) -> f64 {
    let area: f64 = rects.iter().map(|r| r.w * r.h).sum();
    if area <= 0.0 {
        return 0.0;
    }
    // Coordinate along the depth direction and the extent of each rect.
    let ext = |r: &Rect| {
        if about_y_depth {
            (r.cy - r.h / 2.0, r.cy + r.h / 2.0, r.w)
        } else {
            (r.cx - r.w / 2.0, r.cx + r.w / 2.0, r.h)
        }
    };
    let lo = rects.iter().map(|r| ext(r).0).fold(f64::INFINITY, f64::min);
    let hi = rects
        .iter()
        .map(|r| ext(r).1)
        .fold(f64::NEG_INFINITY, f64::max);
    // Area below level t and its first moment about t.
    let below = |t: f64| -> (f64, f64) {
        let (mut a, mut q) = (0.0, 0.0);
        for r in rects {
            let (r0, r1, width) = ext(r);
            let top = r1.min(t);
            if top > r0 {
                let hgt = top - r0;
                a += width * hgt;
                q += width * hgt * (t - (r0 + top) / 2.0);
            }
        }
        (a, q)
    };
    let (mut a, mut b) = (lo, hi);
    for _ in 0..80 {
        let mid = (a + b) / 2.0;
        if below(mid).0 < area / 2.0 {
            a = mid;
        } else {
            b = mid;
        }
    }
    let t = (a + b) / 2.0;
    let (_, q_below) = below(t);
    // First moment of the area above t about t.
    let mut q_above = 0.0;
    for r in rects {
        let (r0, r1, width) = ext(r);
        let bot = r0.max(t);
        if r1 > bot {
            let hgt = r1 - bot;
            q_above += width * hgt * ((bot + r1) / 2.0 - t);
        }
    }
    q_below + q_above
}

/// Rectangle assembly of a plate section (mm dims).  Empty for pipe /
/// solid / other shapes (closed-form Z is used there by the caller).
pub fn plate_rects(kind: ShapeKind, d: &PlateDims) -> Vec<Rect> {
    let (h, b, tw, tf) = (d.h, d.b, d.tw, d.tf);
    if h <= 0.0 || b <= 0.0 || tw <= 0.0 || tf <= 0.0 {
        return Vec::new();
    }
    let flange = |cy: f64, w: f64, cx: f64| Rect { w, h: tf, cx, cy };
    match kind {
        ShapeKind::I => vec![
            flange(h / 2.0 - tf / 2.0, b, 0.0),
            flange(-h / 2.0 + tf / 2.0, b, 0.0),
            Rect {
                w: tw,
                h: (h - 2.0 * tf).max(0.0),
                cx: 0.0,
                cy: 0.0,
            },
        ],
        ShapeKind::Box => vec![
            flange(h / 2.0 - tf / 2.0, b, 0.0),
            flange(-h / 2.0 + tf / 2.0, b, 0.0),
            Rect {
                w: tw,
                h: (h - 2.0 * tf).max(0.0),
                cx: b / 2.0 - tw / 2.0,
                cy: 0.0,
            },
            Rect {
                w: tw,
                h: (h - 2.0 * tf).max(0.0),
                cx: -b / 2.0 + tw / 2.0,
                cy: 0.0,
            },
        ],
        ShapeKind::Channel => vec![
            // Web at the left, flanges to the right (centroid offset is
            // ignored for Z — partial, flagged by the caller).
            Rect {
                w: tw,
                h,
                cx: -b / 2.0 + tw / 2.0,
                cy: 0.0,
            },
            flange(h / 2.0 - tf / 2.0, b - tw, tw / 2.0),
            flange(-h / 2.0 + tf / 2.0, b - tw, tw / 2.0),
        ],
        ShapeKind::Tee => vec![
            flange(h / 2.0 - tf / 2.0, b, 0.0),
            Rect {
                w: tw,
                h: (h - tf).max(0.0),
                cx: 0.0,
                cy: -tf / 2.0,
            },
        ],
        ShapeKind::Angle => vec![
            Rect {
                w: tf,
                h,
                cx: -b / 2.0 + tf / 2.0,
                cy: 0.0,
            },
            Rect {
                w: (b - tf).max(0.0),
                h: tf,
                cx: tf / 2.0,
                cy: -h / 2.0 + tf / 2.0,
            },
        ],
        _ => Vec::new(),
    }
}

/// Plastic moduli (major, minor) from the plate dims, closed form for
/// pipe / solid shapes; `(0, 0)` when unknown.
pub fn plastic_moduli(kind: ShapeKind, d: &PlateDims) -> (f64, f64) {
    match kind {
        ShapeKind::Pipe if d.h > 0.0 && d.tf > 0.0 => {
            let di = (d.h - 2.0 * d.tf).max(0.0);
            let z = (d.h.powi(3) - di.powi(3)) / 6.0;
            (z, z)
        }
        ShapeKind::SolidRect if d.h > 0.0 && d.b > 0.0 => {
            (d.b * d.h * d.h / 4.0, d.h * d.b * d.b / 4.0)
        }
        ShapeKind::SolidCircle if d.h > 0.0 => {
            let z = d.h.powi(3) / 6.0;
            (z, z)
        }
        _ => {
            let r = plate_rects(kind, d);
            if r.is_empty() {
                (0.0, 0.0)
            } else {
                (plastic_modulus_y(&r), plastic_modulus_x(&r))
            }
        }
    }
}

/// Warping constant estimate (mm⁶): I-section Cw ≈ I_minor·(h−tf)²/4,
/// channel thin-walled centreline form; 0 for closed/other shapes.
pub fn warping_estimate(kind: ShapeKind, d: &PlateDims, i_minor: f64) -> f64 {
    match kind {
        ShapeKind::I if d.h > d.tf => i_minor * (d.h - d.tf).powi(2) / 4.0,
        ShapeKind::Channel if d.h > d.tf && d.b > d.tw => {
            // Cw = tf·b'³·h'²/12 · (3b'tf + 2h'tw)/(6b'tf + h'tw),
            // b' = b − tw/2, h' = h − tf (centreline model).
            let bp = d.b - d.tw / 2.0;
            let hp = d.h - d.tf;
            d.tf * bp.powi(3) * hp * hp / 12.0 * (3.0 * bp * d.tf + 2.0 * hp * d.tw)
                / (6.0 * bp * d.tf + hp * d.tw)
        }
        _ => 0.0,
    }
}

/// Torsion constant estimate Σb·t³/3 for open plate sections (mm⁴).
pub fn torsion_estimate(kind: ShapeKind, d: &PlateDims) -> f64 {
    let (h, b, tw, tf) = (d.h, d.b, d.tw, d.tf);
    match kind {
        ShapeKind::I | ShapeKind::Channel => (2.0 * b * tf.powi(3) + h * tw.powi(3)) / 3.0,
        ShapeKind::Tee => (b * tf.powi(3) + h * tw.powi(3)) / 3.0,
        ShapeKind::Angle => ((h + b) * tf.powi(3)) / 3.0,
        ShapeKind::Pipe if h > 0.0 && tf > 0.0 => {
            let di = (h - 2.0 * tf).max(0.0);
            std::f64::consts::PI / 32.0 * (h.powi(4) - di.powi(4))
        }
        ShapeKind::Box if h > 0.0 && b > 0.0 && tw > 0.0 && tf > 0.0 => {
            // Bredt: J = 4Am² / Σ(s/t), mid-line dimensions.
            let (bm, hm) = (b - tw, h - tf);
            let am = bm * hm;
            4.0 * am * am / (2.0 * bm / tf + 2.0 * hm / tw)
        }
        _ => 0.0,
    }
}
