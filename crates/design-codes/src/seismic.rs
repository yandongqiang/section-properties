//! Seismic detailing checks — GB 50011-2010 + GB 50017-2017.
//!
//! These checks are separate from [`crate::gb50017`] because they require
//! seismic-specific input (seismic grade, plastic moduli ratios) that does not
//! fit in [`crate::DesignInput`].
//!
//! # Implemented checks
//!
//! | Function | Clause | Expression |
//! |---|---|---|
//! | [`check_seismic_section`] | GB 50011 Table 8.3.1 | `max(b/t, h_w/t_w) / limit ≤ 1` |
//! | [`check_strong_column_weak_beam`] | GB 50011 8.2.5 | `η·ΣW_b / ΣW_c ≤ 1` |
//!
//! All inputs are SI: lengths in m, forces/strengths in Pa or N·m.
//!
//! # Scope
//!
//! Only **frame structures** (框架结构) are covered. Concentrically braced
//! frames (中心支撑框架), eccentrically braced frames (偏心支撑框架), and
//! steel plate shear walls have different and stricter detailing rules that are
//! not implemented.

use crate::CheckResult;

/// Seismic grade (抗震等级), GB 50011-2010.
///
/// Grade 1 is the highest ductility demand; grade 4 the lowest. The grade
/// determines the width-to-thickness limits and the strong-column-weak-beam
/// amplification factor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum SeismicGrade {
    /// 一级 — highest ductility demand.
    One,
    /// 二级.
    Two,
    /// 三级.
    Three,
    /// 四级 — lowest ductility demand.
    #[default]
    Four,
}

/// Strong-column-weak-beam amplification factor `η` (GB 50011-2010 clause 8.2.5).
///
/// | Grade | η |
/// |---|---|
/// | 1 | 1.2 |
/// | 2 | 1.1 |
/// | 3 | 1.0 |
/// | 4 | 1.0 |
#[must_use]
pub fn strong_column_factor(grade: SeismicGrade) -> f64 {
    match grade {
        SeismicGrade::One => 1.2,
        SeismicGrade::Two => 1.1,
        SeismicGrade::Three | SeismicGrade::Four => 1.0,
    }
}

/// Seismic flange width-to-thickness limit for frame beams, as a multiple of
/// `√(235/f_y)` (GB 50011-2010 Table 8.3.1).
///
/// | Grade | b/t limit |
/// |---|---|
/// | 1 | 9 |
/// | 2 | 10 |
/// | 3 | 11 |
/// | 4 | 15 (same as non-seismic class 3) |
#[must_use]
pub fn seismic_flange_limit(grade: SeismicGrade) -> f64 {
    match grade {
        SeismicGrade::One => 9.0,
        SeismicGrade::Two => 10.0,
        SeismicGrade::Three => 11.0,
        SeismicGrade::Four => 15.0,
    }
}

/// Seismic web height-to-thickness limit for frame beams, as a multiple of
/// `√(235/f_y)` (GB 50011-2010 Table 8.3.1).
///
/// | Grade | h_w/t_w limit |
/// |---|---|
/// | 1 | 72 |
/// | 2 | 80 |
/// | 3 | 90 |
/// | 4 | 150 (same as non-seismic class 3) |
#[must_use]
pub fn seismic_web_limit(grade: SeismicGrade) -> f64 {
    match grade {
        SeismicGrade::One => 72.0,
        SeismicGrade::Two => 80.0,
        SeismicGrade::Three => 90.0,
        SeismicGrade::Four => 150.0,
    }
}

/// Steel grade normalisation factor `√(235/f_y)`.
fn grade_factor(fy: f64) -> f64 {
    (235.0e6 / fy).sqrt()
}

// ── Seismic section classification ──────────────────────────────────────

/// Section dimensions for the seismic width-to-thickness check, SI.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SeismicSectionInput {
    /// Half flange width `b_f` [m]. Set to `0.0` for sections without flanges.
    pub bf: f64,
    /// Flange thickness `t_f` [m]. Set to `0.0` for sections without flanges.
    pub tf: f64,
    /// Web depth between flange roots `h_w` [m].
    pub hw: f64,
    /// Web thickness `t_w` [m].
    pub tw: f64,
    /// Nominal yield strength `f_y` [Pa].
    pub fy: f64,
}

/// Check seismic width-to-thickness limits for a frame beam —
/// GB 50011-2010 Table 8.3.1.
///
/// ```text
/// utilisation = max( (b_f/t_f) / (limit_flange·√(235/f_y)),
///                    (h_w/t_w) / (limit_web·√(235/f_y)) )
/// ```
///
/// The limits depend on the seismic grade: grade 1 is the strictest. When
/// `b_f` or `t_f` is zero (no flanges), only the web ratio is checked.
///
/// **Column limits are not implemented** — frame columns use different (and
/// generally stricter) limits than frame beams, and the column axial force
/// ratio enters the limit (GB 50011 clause 8.3.2). This function applies the
/// **beam** limits.
#[must_use]
pub fn check_seismic_section(input: &SeismicSectionInput, grade: SeismicGrade) -> CheckResult {
    let gf = grade_factor(input.fy);
    let flange_limit = seismic_flange_limit(grade) * gf;
    let web_limit = seismic_web_limit(grade) * gf;

    let flange_ratio = if input.bf > 0.0 && input.tf > 0.0 {
        Some(input.bf / input.tf)
    } else {
        None
    };
    let web_ratio = input.hw / input.tw;

    let flange_util = flange_ratio.map(|r| r / flange_limit);
    let web_util = web_ratio / web_limit;

    let (demand, detail) = match flange_util {
        Some(fu) => {
            let max_util = fu.max(web_util);
            let detail = format!(
                "GB 50011-2010 Table 8.3.1 (grade {:?}, beam): \
                 b_f/t_f = {:.4}/{:.4} = {:.4} (limit {:.4}·√(235/f_y) = {:.4}), \
                 h_w/t_w = {:.4}/{:.4} = {:.4} (limit {:.4}·√(235/f_y) = {:.4}); \
                 utilisation = {:.6}{}",
                grade,
                input.bf,
                input.tf,
                input.bf / input.tf,
                seismic_flange_limit(grade),
                flange_limit,
                input.hw,
                input.tw,
                web_ratio,
                seismic_web_limit(grade),
                web_limit,
                max_util,
                if max_util > 1.0 {
                    " (exceeds seismic limit)"
                } else {
                    ""
                },
            );
            (max_util, detail)
        }
        None => {
            let detail = format!(
                "GB 50011-2010 Table 8.3.1 (grade {:?}, beam): no flange (b_f = 0); \
                 h_w/t_w = {:.4}/{:.4} = {:.4} (limit {:.4}·√(235/f_y) = {:.4}); \
                 utilisation = {:.6}",
                grade,
                input.hw,
                input.tw,
                web_ratio,
                seismic_web_limit(grade),
                web_limit,
                web_util,
            );
            (web_util, detail)
        }
    };
    CheckResult {
        name: "seismic_section_class",
        utilization: demand,
        capacity: 1.0,
        demand,
        governing: false,
        detail,
    }
}

// ── Strong column weak beam ─────────────────────────────────────────────

/// Input for the strong-column-weak-beam check, SI.
///
/// The caller supplies the **sums** `Σ(W_pc · f_yc)` and `Σ(W_pb · f_yb)`
/// over all columns and beams framing into the joint, not individual values.
/// This is because GB 50011 clause 8.2.5 checks the joint as a whole.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StrongColumnWeakBeamInput {
    /// `Σ(W_pc · f_yc)` — sum of column plastic section moduli times yield
    /// strengths at the joint [N·m].
    pub column_capacity: f64,
    /// `Σ(W_pb · f_yb)` — sum of beam plastic section moduli times yield
    /// strengths at the joint [N·m].
    pub beam_capacity: f64,
}

/// Check strong-column-weak-beam — GB 50011-2010 clause 8.2.5.
///
/// ```text
/// Σ(W_pc · f_yc) ≥ η · Σ(W_pb · f_yb)
/// utilisation = η · Σ(W_pb · f_yb) / Σ(W_pc · f_yc)
/// ```
///
/// `η` depends on the seismic grade (see [`strong_column_factor`]). The check
/// is evaluated at each beam-column joint: the column sum is over the columns
/// above and below the joint, the beam sum over the beams on both sides.
///
/// When `column_capacity` is zero the utilisation is infinite (the joint has no
/// column capacity and cannot satisfy the inequality).
#[must_use]
pub fn check_strong_column_weak_beam(
    input: &StrongColumnWeakBeamInput,
    grade: SeismicGrade,
) -> CheckResult {
    let eta = strong_column_factor(grade);
    let demand = eta * input.beam_capacity;
    let capacity = input.column_capacity;

    if capacity <= 0.0 {
        let detail = format!(
            "GB 50011-2010 8.2.5: Σ(W_pc·f_yc) = {capacity:.6e} ≤ 0 — \
             no column capacity; strong-column-weak-beam cannot be satisfied"
        );
        return CheckResult {
            name: "strong_column_weak_beam",
            utilization: f64::INFINITY,
            capacity,
            demand,
            governing: false,
            detail,
        };
    }

    let detail = format!(
        "GB 50011-2010 8.2.5 (grade {:?}): η = {eta}, \
         Σ(W_pc·f_yc) = {capacity:.6e} N·m, Σ(W_pb·f_yb) = {:.6e} N·m; \
         η·Σ(W_pb·f_yb) / Σ(W_pc·f_yc) = {demand:.6e}/{capacity:.6e} = {:.6}",
        grade,
        input.beam_capacity,
        demand / capacity
    );
    CheckResult {
        name: "strong_column_weak_beam",
        utilization: demand / capacity,
        capacity,
        demand,
        governing: false,
        detail,
    }
}
