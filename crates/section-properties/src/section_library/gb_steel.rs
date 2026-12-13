//! Chinese hot-rolled steel shapes checked against the standards.
//!
//! * GB/T 706-2016 *Hot rolled section steel*, Annex A (normative):
//!   Table A.1 I-beams (工字钢), Table A.2 channels (槽钢),
//!   Table A.3 equal-leg angles (等边角钢).  The inner flange faces of
//!   I-beams slope 1:6 and those of channels 1:10 (GB/T 706 §1 "腿部内侧
//!   有斜度"); `t` is the flange thickness at mid-leg, `r` the root radius
//!   and `r1` the toe radius.  Equal angles use `r1 = d/3`.
//!   Sources (fetched 2026-12-08): full text
//!   <https://ko.synergia-fab.com/uploads/41683/files/GB_T706-2016-HR-Profile-Steel.pdf>,
//!   Aspose copy <https://bzw.kqqw.com/BBBW/BZXZ_35647DBD2A18271820250715.pdf>,
//!   cross-checked with <https://indumor.com/en/tables/chinese-i-beam-channel-sizes.php>
//!   (states the values are unchanged in GB/T 706-2026) and
//!   <https://www.jlc-jdgf.com/mcbook/new03105.htm> (equal angles, r1 = d/3).
//!   Table A.4 (unequal angles) could not be read from any public copy
//!   (garbled text layer), so the `LUA…` rows in [`AngleSection`] remain
//!   unverified.
//! * GB/T 11263-2017 *Hot-rolled H and cut T section steel*, Table 1
//!   (HW / HM / HN).  Source: <https://www.jlcfa.com/mcbook/new03119.htm>,
//!   cross-checked with the draft copy on scribd and 164580.com.  Rows
//!   marked `typo_corrected` carry an obvious transcription typo in the
//!   handbook page that was fixed (HN125×60 Iy 291 → 29.1, HN506×201 Ix
//!   58500 → 55500 from its Wx, HM482 Iy 67600 → 6760, HM588 Ix/Wy,
//!   HM594 Ix, HW250×255 A 103.6 → 103.9).
//!
//! Section geometry is built with the tapered-flange builders so the
//! computed A / I / W / i agree with the tabulated values (tests below).
//! A handful of printed values in GB/T 706 differ by more than 1 % from the
//! standard's own geometry (marked † by Indumor); those are kept as
//! `dagger_x` / `dagger_y` and excluded from the tight tolerance check.

use crate::geometry::{Point, Polygon};
use crate::section::Section;
use crate::section_library::{ParametricSection, TaperedFlangeChannel, TaperedFlangeISection};

pub use super::gb_tables::*;

/// Inner flange slope of GB/T 706 I-beams (1:6), degrees.
pub fn gb_i_slope_deg() -> f64 {
    (1.0f64 / 6.0).atan().to_degrees()
}

/// Inner flange slope of GB/T 706 channels (1:10), degrees.
pub fn gb_channel_slope_deg() -> f64 {
    (1.0f64 / 10.0).atan().to_degrees()
}

/// One row of GB/T 706-2016 Table A.1 (mm / cm units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbIRow {
    pub name: &'static str,
    pub h: f64,
    pub b: f64,
    pub d: f64,
    pub t: f64,
    pub r: f64,
    pub r1: f64,
    pub a: f64,
    pub ix: f64,
    pub wx: f64,
    pub rx: f64,
    pub iy: f64,
    pub wy: f64,
    pub ry: f64,
    /// Printed Ix/Wx/ix differ >1 % from the geometry (Indumor †).
    pub dagger_x: bool,
    /// Printed Iy/Wy/iy differ >1 % from the geometry (Indumor †).
    pub dagger_y: bool,
}

/// One row of GB/T 706-2016 Table A.2.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbChannelRow {
    pub name: &'static str,
    pub h: f64,
    pub b: f64,
    pub d: f64,
    pub t: f64,
    pub r: f64,
    pub r1: f64,
    pub a: f64,
    pub ix: f64,
    pub wx: f64,
    pub rx: f64,
    pub iy: f64,
    pub wy: f64,
    pub ry: f64,
    pub z0: f64,
    pub dagger_x: bool,
    pub dagger_y: bool,
}

/// One row of GB/T 706-2016 Table A.3 (equal-leg angle).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbAngleRow {
    pub b: f64,
    pub d: f64,
    pub r: f64,
    pub a: f64,
    pub ix: f64,
    pub z0: f64,
}

impl GbAngleRow {
    /// Toe radius r1 = d/3 (GB/T 706 Table A.3 note).
    pub fn r1(&self) -> f64 {
        self.d / 3.0
    }
    /// Standard short name, e.g. `∠100×10`.
    pub fn name(&self) -> String {
        format!("∠{}×{}", fmt_num(self.b), fmt_num(self.d))
    }
}

/// One row of GB/T 11263-2017 Table 1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbHRow {
    pub series: &'static str,
    pub nominal_h: f64,
    pub nominal_b: f64,
    pub h: f64,
    pub b: f64,
    pub t1: f64,
    pub t2: f64,
    pub r: f64,
    pub a: f64,
    pub ix: f64,
    pub iy: f64,
    pub wx: f64,
    pub wy: f64,
    /// The row a bare nominal key (`HW200X200`) resolves to.
    pub primary: bool,
    pub typo_corrected: bool,
}

impl GbHRow {
    /// Full designation, e.g. `HW200X204X12X12`.
    pub fn name(&self) -> String {
        format!(
            "{}{}X{}X{}X{}",
            self.series,
            fmt_num(self.h),
            fmt_num(self.b),
            fmt_num(self.t1),
            fmt_num(self.t2)
        )
    }
}

fn fmt_num(v: f64) -> String {
    if (v - v.round()).abs() < 1e-9 {
        format!("{}", v.round() as i64)
    } else {
        format!("{v}")
    }
}

/// Parse `"20A"` / `"12.6"` into (number, optional letter).
fn parse_size(s: &str) -> Option<(f64, Option<char>)> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    let (num, letter) = match s.chars().last() {
        Some(c) if c.is_ascii_alphabetic() => (&s[..s.len() - 1], Some(c.to_ascii_lowercase())),
        _ => (s, None),
    };
    if num.is_empty() || !num.chars().all(|c| c.is_ascii_digit() || c == '.') {
        return None;
    }
    if letter.is_some_and(|l| !matches!(l, 'a' | 'b' | 'c')) {
        return None;
    }
    Some((num.parse().ok()?, letter))
}

fn row_key(num: f64, letter: Option<char>) -> String {
    match letter {
        Some(l) => format!("{}{l}", fmt_num(num)),
        None => fmt_num(num),
    }
}

/// Look up a GB/T 706 I-beam.  Accepts the standard short form (`I20a`,
/// `工20a`, `I12.6`) and the crate's legacy millimetre keys (`I200A`).
pub fn gb706_i_row(designation: &str) -> Option<&'static GbIRow> {
    let d = designation.trim();
    let rest = d
        .strip_prefix('I')
        .or_else(|| d.strip_prefix('i'))
        .or_else(|| d.strip_prefix('工'))
        .or_else(|| d.strip_prefix('Ⅰ'))?;
    let (mut num, letter) = parse_size(rest)?;
    if num >= 100.0 && !rest.contains('.') {
        num /= 10.0; // legacy key in mm (I200A → 20a)
    }
    let key = row_key(num, letter);
    GB_I_ROWS.iter().find(|r| r.name == key)
}

/// Look up a GB/T 706 channel.  Accepts `[20a`, `槽20a`, `C20a` (cm) and the
/// legacy millimetre keys `C200A`, `C50`, `C63`.
pub fn gb706_channel_row(designation: &str) -> Option<&'static GbChannelRow> {
    let d = designation.trim();
    let (rest, legacy_ok) = if let Some(r) = d.strip_prefix('[') {
        (r, false)
    } else if let Some(r) = d.strip_prefix('槽') {
        (r, false)
    } else {
        (d.strip_prefix('C').or_else(|| d.strip_prefix('c'))?, true)
    };
    let (mut num, letter) = parse_size(rest)?;
    if legacy_ok && num >= 50.0 && !rest.contains('.') {
        num /= 10.0; // legacy mm keys
    }
    let key = row_key(num, letter);
    GB_CHANNEL_ROWS.iter().find(|r| r.name == key)
}

/// Look up a GB/T 706 equal-leg angle: `∠100×10`, `∠100×100×10`,
/// `LA100X10` (legacy key).
pub fn gb706_equal_angle_row(designation: &str) -> Option<&'static GbAngleRow> {
    let d = designation.trim().to_uppercase().replace(['×', '*'], "X");
    let rest = d.strip_prefix('∠').or_else(|| d.strip_prefix("LA"))?;
    let parts: Vec<&str> = rest.split('X').collect();
    let (b, t) = match parts.as_slice() {
        [b, t] => (b.parse::<f64>().ok()?, t.parse::<f64>().ok()?),
        [b1, b2, t] => {
            let b1: f64 = b1.parse().ok()?;
            let b2: f64 = b2.parse().ok()?;
            if (b1 - b2).abs() > 1e-9 {
                return None;
            }
            (b1, t.parse().ok()?)
        }
        _ => return None,
    };
    GB_EQUAL_ANGLE_ROWS
        .iter()
        .find(|r| (r.b - b).abs() < 1e-9 && (r.d - t).abs() < 1e-9)
}

/// Look up a GB/T 11263 H-beam: `HW200X200` (nominal → primary row) or a
/// full `HW200X204X12X12` / `H200X204X12X12`.
pub fn gb11263_h_row(designation: &str) -> Option<&'static GbHRow> {
    let d = designation.trim().to_uppercase().replace(['×', '*'], "X");
    let (series, rest) = if let Some(r) = d.strip_prefix("HW") {
        (Some("HW"), r)
    } else if let Some(r) = d.strip_prefix("HM") {
        (Some("HM"), r)
    } else if let Some(r) = d.strip_prefix("HN") {
        (Some("HN"), r)
    } else {
        (None, d.strip_prefix('H')?)
    };
    let nums: Option<Vec<f64>> = rest.split('X').map(|p| p.parse::<f64>().ok()).collect();
    let nums = nums?;
    let eq = |a: f64, b: f64| (a - b).abs() < 1e-9;
    match (series, nums.as_slice()) {
        (Some(s), [h, b]) => GB_H_ROWS
            .iter()
            .find(|r| r.series == s && r.primary && eq(r.nominal_h, *h) && eq(r.nominal_b, *b)),
        (s, [h, b, t1, t2]) => GB_H_ROWS.iter().find(|r| {
            s.is_none_or(|s| r.series == s)
                && eq(r.h, *h)
                && eq(r.b, *b)
                && eq(r.t1, *t1)
                && eq(r.t2, *t2)
        }),
        _ => None,
    }
}

/// Standard short names of every GB/T 706 I-beam (`I10` … `I63c`).
pub fn gb706_i_designations() -> Vec<String> {
    GB_I_ROWS.iter().map(|r| format!("I{}", r.name)).collect()
}

/// Standard short names of every GB/T 706 channel (`[5` … `[40c`).
pub fn gb706_channel_designations() -> Vec<String> {
    GB_CHANNEL_ROWS
        .iter()
        .map(|r| format!("[{}", r.name))
        .collect()
}

/// Standard names of every GB/T 706 equal angle (`∠20×3` …).
pub fn gb706_equal_angle_designations() -> Vec<String> {
    GB_EQUAL_ANGLE_ROWS.iter().map(|r| r.name()).collect()
}

/// Full names of every GB/T 11263 HW/HM/HN row.
pub fn gb11263_h_designations() -> Vec<String> {
    GB_H_ROWS.iter().map(|r| r.name()).collect()
}

// ── geometry ────────────────────────────────────────────────────────────

fn shift(section: Section, dx: f64, dy: f64) -> Section {
    let pts = section
        .outer
        .vertices
        .iter()
        .map(|p| Point::new(p.x + dx, p.y + dy))
        .collect();
    Section::new(Polygon::new(pts), vec![])
}

/// Tapered (1:6) I-beam outline centred on the origin.  Inputs in metres.
pub fn gb_tapered_i_outline(
    h: f64,
    b: f64,
    d: f64,
    t: f64,
    r: f64,
    r1: f64,
    slope_deg: f64,
) -> Section {
    let s = TaperedFlangeISection::new(h, b, t, d, r, r1, slope_deg, 12).build();
    shift(s, -b / 2.0, -h / 2.0)
}

/// Tapered (1:10) channel outline: web back on x = 0, centred vertically.
pub fn gb_tapered_channel_outline(
    h: f64,
    b: f64,
    d: f64,
    t: f64,
    r: f64,
    r1: f64,
    slope_deg: f64,
) -> Section {
    let s = TaperedFlangeChannel::new(h, b, t, d, r, r1, slope_deg, 12).build();
    shift(s, 0.0, -h / 2.0)
}

/// Angle outline with root radius `r` and toe radius `r1` on the inner
/// corner of both leg tips.  Leg `a` along +x, leg `b` along +y, heel at the
/// origin (not centred).  Inputs in metres.
pub fn rounded_angle_outline(a: f64, b: f64, t: f64, r: f64, r1: f64) -> Vec<Point> {
    use std::f64::consts::{FRAC_PI_2, PI};
    let n = 12usize;
    let arc = |pts: &mut Vec<Point>, cx: f64, cy: f64, rad: f64, a0: f64, a1: f64| {
        for i in 0..=n {
            let th = a0 + (a1 - a0) * i as f64 / n as f64;
            pts.push(Point::new(cx + rad * th.cos(), cy + rad * th.sin()));
        }
    };
    let mut p = vec![Point::new(0.0, 0.0), Point::new(a, 0.0)];
    if r1 > 0.0 {
        arc(&mut p, a - r1, t - r1, r1, 0.0, FRAC_PI_2);
    } else {
        p.push(Point::new(a, t));
    }
    if r > 0.0 {
        arc(&mut p, t + r, t + r, r, 1.5 * PI, PI);
    } else {
        p.push(Point::new(t, t));
    }
    if r1 > 0.0 {
        arc(&mut p, t - r1, b - r1, r1, 0.0, FRAC_PI_2);
    } else {
        p.push(Point::new(t, b));
    }
    p.push(Point::new(0.0, b));
    let mut clean: Vec<Point> = Vec::with_capacity(p.len());
    for v in p {
        if clean
            .last()
            .is_none_or(|l: &Point| (l.x - v.x).abs() > 1e-12 || (l.y - v.y).abs() > 1e-12)
        {
            clean.push(v);
        }
    }
    clean
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::section_library::{AngleSection, ChannelSection, ISection};

    struct Props {
        a: f64,
        ix: f64,
        iy: f64,
        cx: f64,
        cy: f64,
    }

    /// A [cm²], Ix/Iy about centroid [cm⁴], centroid [cm].
    fn props(s: &Section) -> Props {
        let a = s.area();
        let c = s.centroid();
        Props {
            a: a * 1e4,
            ix: s.outer.centroidal_moment_of_inertia_x() * 1e8,
            iy: s.outer.centroidal_moment_of_inertia_y() * 1e8,
            cx: c.x * 100.0,
            cy: c.y * 100.0,
        }
    }

    macro_rules! check {
        ($errs:ident, $c:expr) => {
            if !$c {
                $errs.push(stringify!($c).to_string());
            }
        };
        ($errs:ident, $c:expr, $($fmt:tt)+) => {
            if !$c {
                $errs.push(format!($($fmt)+));
            }
        };
    }

    fn report(errs: Vec<String>) {
        assert!(
            errs.is_empty(),
            "{} deviations:\n{}",
            errs.len(),
            errs.join("\n")
        );
    }

    fn rel(a: f64, b: f64) -> f64 {
        (a - b).abs() / b.abs()
    }

    #[test]
    fn gb706_i_beams_match_table_a1() {
        let mut errs: Vec<String> = Vec::new();
        let mut worst = 0.0f64;
        for r in GB_I_ROWS {
            let s = ISection::from_designation(&format!("I{}", r.name))
                .unwrap_or_else(|| panic!("I{} missing", r.name));
            let p = props(&s.build());
            let a_formula =
                (r.h * r.d + 2.0 * r.t * (r.b - r.d) + 0.577 * (r.r * r.r - r.r1 * r.r1)) / 100.0;
            check!(
                errs,
                rel(r.a, a_formula) < 0.002,
                "I{} table A vs Table 4 formula",
                r.name
            );
            let e_a = rel(p.a, r.a);
            check!(errs, e_a < 0.01, "I{} A {:.3} vs {}", r.name, p.a, r.a);
            let wx = p.ix / (r.h / 20.0);
            let rx = (p.ix / p.a).sqrt();
            if !r.dagger_x {
                check!(
                    errs,
                    rel(p.ix, r.ix) < 0.015,
                    "I{} Ix {:.1} vs {}",
                    r.name,
                    p.ix,
                    r.ix
                );
                check!(
                    errs,
                    rel(wx, r.wx) < 0.015,
                    "I{} Wx {:.1} vs {}",
                    r.name,
                    wx,
                    r.wx
                );
                check!(
                    errs,
                    rel(rx, r.rx) < 0.015,
                    "I{} ix {:.3} vs {}",
                    r.name,
                    rx,
                    r.rx
                );
                worst = worst.max(rel(p.ix, r.ix));
            }
            if !r.dagger_y {
                check!(
                    errs,
                    rel(p.iy, r.iy) < 0.02,
                    "I{} Iy {:.1} vs {}",
                    r.name,
                    p.iy,
                    r.iy
                );
                let wy = p.iy / (r.b / 20.0);
                check!(
                    errs,
                    rel(wy, r.wy) < 0.02,
                    "I{} Wy {:.2} vs {}",
                    r.name,
                    wy,
                    r.wy
                );
            }
        }
        check!(errs, worst < 0.015, "worst Ix deviation {worst}");
        report(errs);
    }

    #[test]
    fn gb706_channels_match_table_a2() {
        let mut errs: Vec<String> = Vec::new();
        for r in GB_CHANNEL_ROWS {
            let s = ChannelSection::from_designation(&format!("[{}", r.name))
                .unwrap_or_else(|| panic!("[{} missing", r.name));
            let p = props(&s.build());
            let a_formula =
                (r.h * r.d + 2.0 * r.t * (r.b - r.d) + 0.339 * (r.r * r.r - r.r1 * r.r1)) / 100.0;
            check!(
                errs,
                rel(r.a, a_formula) < 0.002,
                "[{} table A vs formula",
                r.name
            );
            check!(
                errs,
                rel(p.a, r.a) < 0.01,
                "[{} A {:.3} vs {}",
                r.name,
                p.a,
                r.a
            );
            if !r.dagger_x {
                let wx = p.ix / (r.h / 20.0);
                check!(
                    errs,
                    rel(p.ix, r.ix) < 0.015,
                    "[{} Ix {:.1} vs {}",
                    r.name,
                    p.ix,
                    r.ix
                );
                check!(
                    errs,
                    rel(wx, r.wx) < 0.015,
                    "[{} Wx {:.1} vs {}",
                    r.name,
                    wx,
                    r.wx
                );
                check!(
                    errs,
                    rel((p.ix / p.a).sqrt(), r.rx) < 0.015,
                    "[{} ix",
                    r.name
                );
            }
            if !r.dagger_y {
                check!(
                    errs,
                    rel(p.iy, r.iy) < 0.025,
                    "[{} Iy {:.2} vs {}",
                    r.name,
                    p.iy,
                    r.iy
                );
                check!(
                    errs,
                    (p.cx - r.z0).abs() < 0.03,
                    "[{} Z0 {:.3} vs {}",
                    r.name,
                    p.cx,
                    r.z0
                );
            }
        }
        report(errs);
    }

    #[test]
    fn gb706_equal_angles_match_table_a3() {
        let mut errs: Vec<String> = Vec::new();
        for r in GB_EQUAL_ANGLE_ROWS {
            let key = format!("∠{}×{}", fmt_num(r.b), fmt_num(r.d));
            let s = AngleSection::from_designation(&key).unwrap_or_else(|| panic!("{key} missing"));
            let p = props(&s.build());
            let a_formula =
                (r.d * (2.0 * r.b - r.d) + 0.215 * (r.r * r.r - 2.0 * r.r1() * r.r1())) / 100.0;
            check!(
                errs,
                rel(r.a, a_formula) < 0.003,
                "{key} table A vs formula"
            );
            check!(errs, rel(p.a, r.a) < 0.006, "{key} A {:.3} vs {}", p.a, r.a);
            check!(
                errs,
                rel(p.ix, r.ix) < 0.02,
                "{key} Ix {:.2} vs {}",
                p.ix,
                r.ix
            );
            // Centroid distance from the heel (section is centred on the legs).
            let z0 = p.cx + r.b / 20.0;
            // ∠200×24: printed Z0 5.87 breaks the table's own 0.08 cm / 2 mm
            // progression (geometry 5.84); treated as a printed deviation.
            let z0_tol = if r.b == 200.0 && r.d == 24.0 {
                0.035
            } else {
                0.015
            };
            check!(
                errs,
                (z0 - r.z0).abs() < z0_tol,
                "{key} Z0 {z0:.3} vs {}",
                r.z0
            );
            let _ = p.cy;
        }
        report(errs);
    }

    #[test]
    fn gb11263_h_beams_match_table_1() {
        let mut errs: Vec<String> = Vec::new();
        for r in GB_H_ROWS {
            let s = ISection::from_designation(&r.name())
                .unwrap_or_else(|| panic!("{} missing", r.name()));
            let p = props(&s.build());
            let a_formula =
                (r.t1 * (r.h - 2.0 * r.t2) + 2.0 * r.b * r.t2 + 0.858 * r.r * r.r) / 100.0;
            check!(
                errs,
                rel(r.a, a_formula) < 0.003,
                "{} table A {} vs formula {a_formula}",
                r.name(),
                r.a
            );
            check!(
                errs,
                rel(p.a, r.a) < 0.005,
                "{} A {:.3} vs {}",
                r.name(),
                p.a,
                r.a
            );
            check!(
                errs,
                rel(p.ix, r.ix) < 0.012,
                "{} Ix {:.0} vs {}",
                r.name(),
                p.ix,
                r.ix
            );
            check!(
                errs,
                rel(p.iy, r.iy) < 0.012,
                "{} Iy {:.1} vs {}",
                r.name(),
                p.iy,
                r.iy
            );
            let wx = p.ix / (r.h / 20.0);
            check!(
                errs,
                rel(wx, r.wx) < 0.012,
                "{} Wx {:.0} vs {}",
                r.name(),
                wx,
                r.wx
            );
        }
        report(errs);
    }

    #[test]
    fn legacy_keys_resolve_to_standard_rows() {
        let mut errs: Vec<String> = Vec::new();
        assert_eq!(gb706_i_row("I200A").unwrap().name, "20a");
        assert_eq!(gb706_i_row("I20a").unwrap().name, "20a");
        assert_eq!(gb706_i_row("工12.6").unwrap().name, "12.6");
        assert_eq!(gb706_i_row("I100").unwrap().name, "10");
        check!(errs, gb706_i_row("I600A").is_none());
        check!(errs, gb706_i_row("IPE200").is_none());
        assert_eq!(gb706_channel_row("C200A").unwrap().name, "20a");
        assert_eq!(gb706_channel_row("C63").unwrap().name, "6.3");
        assert_eq!(gb706_channel_row("[6.5").unwrap().name, "6.5");
        check!(errs, gb706_channel_row("C75").is_none());
        check!(errs, gb706_channel_row("C75X50X15").is_none());
        assert_eq!(gb706_equal_angle_row("LA100X10").unwrap().b, 100.0);
        assert_eq!(gb706_equal_angle_row("∠250×250×35").unwrap().d, 35.0);
        assert_eq!(gb11263_h_row("HM500X300").unwrap().h, 488.0);
        assert_eq!(gb11263_h_row("H400X408X21X21").unwrap().series, "HW");
        check!(errs, gb11263_h_row("HM100X100").is_none());
        // Legacy non-standard keys still resolve (old geometry) for file compat.
        check!(errs, ISection::from_designation("I600A").is_some());
        check!(errs, ChannelSection::from_designation("C75").is_some());
        check!(errs, ISection::from_designation("HM100X100").is_some());
        report(errs);
    }

    #[test]
    fn i20a_now_matches_standard_area() {
        let mut errs: Vec<String> = Vec::new();
        let s = ISection::from_designation("I20a").unwrap();
        check!(errs, (s.flange_thickness - 0.0114).abs() < 1e-12);
        let a = s.build().area() * 1e4;
        check!(errs, rel(a, 35.55) < 0.005, "A = {a}");
        check!(errs, is_gb_standard_designation("I200A"));
        check!(errs, !is_gb_standard_designation("I600A"));
        report(errs);
    }
}

/// `true` when the designation resolves to a row of GB/T 706 Tables
/// A.1–A.3 or GB/T 11263 Table 1 (i.e. it is a verified standard size).
pub fn is_gb_standard_designation(designation: &str) -> bool {
    gb706_i_row(designation).is_some()
        || gb706_channel_row(designation).is_some()
        || gb706_equal_angle_row(designation).is_some()
        || gb11263_h_row(designation).is_some()
}
