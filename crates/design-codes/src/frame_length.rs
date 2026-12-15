//! Frame column effective-length factor K (building-design round 4,
//! phase 1, 2026-12), GB 50010 §6.2.20 / Appendix-E style.
//!
//! At each column end the beam-to-column linear-stiffness ratio
//! ψ = Σi_beam / Σi_column (i = EI/L) is formed from the model
//! connectivity (model layer); the rotational spring at the joint is
//! R = k_beam · Σi_beam, giving the dimensionless restraint
//! α = R / i_column,this.  K then follows from the exact
//! slope–deflection stability functions of a prismatic column with
//! end rotational springs (the alignment-chart theory), solved
//! numerically — braced (no sway) and unbraced (sway) cases.
//!
//! Limits: α→∞ both ends → K = 0.5 braced / 1.0 unbraced; α = 0
//! both ends → K = 1.0 braced / ∞ unbraced (capped, flagged).
//!
//! **Verification status:** the stability-function solution is exact
//! for the stated spring model; the beam stiffness factors
//! (4 braced / 6 unbraced / 3 far-end-pinned, the usual alignment
//! chart assumptions) and every coefficient are `Partial`,
//! GUI-editable.  GB 50010's printed K tables are not transcribed;
//! ψ here follows the GB definition (beam sum over column sum), the
//! inverse of the AISC G factor.  Not modelled: leaning columns,
//! inelastic stiffness reduction beyond the editable i factors,
//! partial sway / bracing stiffness, tapered members.

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_PARTIAL: &str = "GB 50010 §6.2.20 style / alignment-chart assumption from secondary sources — re-check against the printed standard";

/// Editable frame-length coefficients with provenance (all partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// Beam rotational-stiffness factor, braced: R = k·Σ(EI/L)_beam.
    pub beam_factor_braced: f64,
    /// Beam factor, unbraced (double curvature).
    pub beam_factor_unbraced: f64,
    /// Beam factor when the far end is pinned/released.
    pub beam_factor_pinned: f64,
    /// Column linear-stiffness factor (cracked-section reduction).
    pub column_i_factor: f64,
    /// Beam linear-stiffness factor (cracked-section reduction).
    pub beam_i_factor: f64,
    /// α cap treated as fixed (support rotation restraint).
    pub alpha_fixed: f64,
    /// K cap (unbraced mechanism guard).
    pub k_max: f64,
    /// K floor.
    pub k_min: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            beam_factor_braced: 4.0,
            beam_factor_unbraced: 6.0,
            beam_factor_pinned: 3.0,
            column_i_factor: 1.0,
            beam_i_factor: 1.0,
            alpha_fixed: 1.0e6,
            k_max: 10.0,
            k_min: 0.5,
        }
    }
}

impl Coefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Coefficients::default();
        let p = |key, label, unit, default| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source: SRC_PARTIAL,
        };
        vec![
            p(
                "beam_factor_braced",
                "梁转动刚度系数（无侧移）R=k·ΣEI/L",
                "",
                d.beam_factor_braced,
            ),
            p(
                "beam_factor_unbraced",
                "梁转动刚度系数（有侧移）",
                "",
                d.beam_factor_unbraced,
            ),
            p(
                "beam_factor_pinned",
                "梁远端铰接转动刚度系数",
                "",
                d.beam_factor_pinned,
            ),
            p("column_i_factor", "柱线刚度折减系数", "", d.column_i_factor),
            p("beam_i_factor", "梁线刚度折减系数", "", d.beam_i_factor),
            p("alpha_fixed", "固端 α 上限", "", d.alpha_fixed),
            p("k_max", "K 上限（机构保护）", "", d.k_max),
            p("k_min", "K 下限", "", d.k_min),
        ]
    }
}

/// ψ = Σi_beam / Σi_column at a joint (GB definition).  Returns
/// `f64::INFINITY` when there is no column stiffness.
pub fn psi(sum_i_beam: f64, sum_i_column: f64) -> f64 {
    if sum_i_column > 0.0 {
        sum_i_beam / sum_i_column
    } else {
        f64::INFINITY
    }
}

/// Dimensionless end restraint α = k_beam·Σi_beam / i_column,this.
/// `fixed` (support rotation restraint) returns the α cap.
pub fn alpha(
    sum_i_beam: f64,
    i_column: f64,
    braced: bool,
    fixed: bool,
    coef: &Coefficients,
) -> f64 {
    if fixed {
        return coef.alpha_fixed;
    }
    if i_column <= 0.0 {
        return 0.0;
    }
    let k = if braced {
        coef.beam_factor_braced
    } else {
        coef.beam_factor_unbraced
    };
    k * coef.beam_i_factor * sum_i_beam / (coef.column_i_factor * i_column)
}

// Stability functions scaled by D = 2 − 2cosρ − ρ·sinρ to avoid the
// singularity at ρ = 2π: S = s·D, SC = sc·D with
// s = ρ(sinρ − ρcosρ)/D, sc = ρ(ρ − sinρ)/D.
fn scaled(rho: f64) -> (f64, f64, f64) {
    let (s, c) = rho.sin_cos();
    let d = 2.0 - 2.0 * c - rho * s;
    (rho * (s - rho * c), rho * (rho - s), d)
}

/// Braced determinant (scaled by D², sign-preserving on (π, 2π)):
/// (s+αA)(s+αB) − sc² = 0.
fn det_braced(rho: f64, aa: f64, ab: f64) -> f64 {
    let (s, sc, d) = scaled(rho);
    (s + aa * d) * (s + ab * d) - sc * sc
}

/// Unbraced determinant (rows scaled by D; D > 0 on (0, π)):
/// | s+αA   sc    −(s+sc) |
/// |  sc   s+αB   −(s+sc) |
/// | s+sc  s+sc  ρ²−2(s+sc) |  = 0   (third row unscaled by 1/D
/// after substituting S = s·D etc. — see module derivation; the
/// implementation scales rows 1–2 by D and row 3 by D as well).
fn det_unbraced(rho: f64, aa: f64, ab: f64) -> f64 {
    let (s, sc, d) = scaled(rho);
    let m = [
        [s + aa * d, sc, -(s + sc)],
        [sc, s + ab * d, -(s + sc)],
        [s + sc, s + sc, rho * rho * d - 2.0 * (s + sc)],
    ];
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Smallest root ρ of `det` in (lo, hi] by scan + bisection.
fn first_root(det: impl Fn(f64) -> f64, lo: f64, hi: f64) -> Option<f64> {
    let n = 4000;
    let mut prev_x = lo;
    let mut prev_y = det(lo);
    for i in 1..=n {
        let x = lo + (hi - lo) * i as f64 / n as f64;
        let y = det(x);
        if y == 0.0 {
            return Some(x);
        }
        if prev_y.is_finite() && y.is_finite() && prev_y.signum() != y.signum() {
            let (mut a, mut b) = (prev_x, x);
            let mut fa = prev_y;
            for _ in 0..80 {
                let mid = 0.5 * (a + b);
                let fm = det(mid);
                if fa.signum() == fm.signum() {
                    a = mid;
                    fa = fm;
                } else {
                    b = mid;
                }
            }
            return Some(0.5 * (a + b));
        }
        prev_x = x;
        prev_y = y;
    }
    None
}

/// Effective-length factor K from end restraints αA, αB.
/// Returns (K, capped) where capped means the K cap/floor governed
/// (e.g. unbraced with no rotational restraint).
pub fn k_from_alpha(aa: f64, ab: f64, braced: bool, coef: &Coefficients) -> (f64, bool) {
    // Unbraced with no rotational restraint at either end is a
    // sway mechanism (K → ∞); the determinant's ρ → 0 root is
    // degenerate, so guard it directly.
    if !braced && aa <= 1e-12 && ab <= 1e-12 {
        return (coef.k_max, true);
    }
    let pi = std::f64::consts::PI;
    let rho = if braced {
        // K ∈ [0.5, 1] → ρ ∈ [π, 2π].
        first_root(|r| det_braced(r, aa, ab), pi, 2.0 * pi)
    } else {
        // K ≥ 1 → ρ ∈ (0, π].  Start just above 0 (det → 0 there
        // for the rigid-body sway mode when α = 0).
        first_root(|r| det_unbraced(r, aa, ab), 1e-6, pi)
    };
    match rho {
        Some(rho) if rho > 1e-9 => {
            let k = pi / rho;
            if k > coef.k_max {
                (coef.k_max, true)
            } else if k < coef.k_min {
                (coef.k_min, true)
            } else {
                (k, false)
            }
        }
        _ => (coef.k_max, true),
    }
}

/// K directly from joint stiffness sums: `sum_i_beam_a/b` are the
/// beam linear-stiffness sums at the two ends, `sum_i_col_a/b` the
/// column sums (for ψ reporting), `i_column` this column's i.
/// Fixed ends (support restraint) override the beam spring.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KResult {
    pub k: f64,
    pub psi_a: f64,
    pub psi_b: f64,
    pub alpha_a: f64,
    pub alpha_b: f64,
    pub braced: bool,
    pub capped: bool,
}

#[allow(clippy::too_many_arguments)]
pub fn k_factor(
    sum_i_beam_a: f64,
    sum_i_beam_b: f64,
    sum_i_col_a: f64,
    sum_i_col_b: f64,
    i_column: f64,
    fixed_a: bool,
    fixed_b: bool,
    braced: bool,
    coef: &Coefficients,
) -> KResult {
    let aa = alpha(sum_i_beam_a, i_column, braced, fixed_a, coef);
    let ab = alpha(sum_i_beam_b, i_column, braced, fixed_b, coef);
    let (k, capped) = k_from_alpha(aa, ab, braced, coef);
    KResult {
        k,
        psi_a: psi(sum_i_beam_a, sum_i_col_a),
        psi_b: psi(sum_i_beam_b, sum_i_col_b),
        alpha_a: aa,
        alpha_b: ab,
        braced,
        capped,
    }
}

#[cfg(test)]
#[path = "frame_length_tests.rs"]
mod tests;
