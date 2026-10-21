//! GB 50017-2017 member checks implemented by this crate.
//!
//! # Implemented checks
//!
//! | Name | Clause (2017 / 2003) | Expression |
//! |---|---|---|
//! | `axial_tension` | 7.1.1 / 5.1.1 | `N / (A_n f) ≤ 1` |
//! | `axial_compression_buckling` | 7.2.1 / 5.1.2 + App. D / C | `N / (φ A f) ≤ 1` |
//! | `bending_major` | 6.1.1 / 4.1.1 | `M_y / (γ_x W_y f) ≤ 1` |
//! | `shear` | 6.1.3 / 4.1.2 | `V / (A_w f_v) ≤ 1` (web-area simplification) |
//! | `combined_axial_bending` | 8.1.1 / 5.2.1 | `N/A_n + M_y/(γ_x W_y) + M_z/(γ_z W_z) ≤ f` |
//!
//! Only buckling **curve b** is implemented (see [`ALPHA_1`]). The clause
//! numbers are those of GB 50017-2017; the 2003 equivalents are given because
//! many design offices still quote them.
//!
//! The shear expression is deliberately the web-area form requested for this
//! stage, not clause 6.1.3's `τ = V S / (I t_w)`. It uses the **average** web
//! shear stress and therefore ignores the parabolic distribution: for a rolled
//! I-section it is roughly 10–20 % below the 6.1.3 peak stress. The input does
//! not carry `S` or the relevant `I`, so the exact 6.1.3 check cannot be formed
//! from this data. Treat the shear result accordingly.
//!
//! # What these checks assume
//!
//! The section is compact (no local buckling), the member is doubly symmetric,
//! there is no lateral-torsional buckling check, and forces are already
//! factored design values. See the crate-level "limit states NOT implemented"
//! list before relying on a report.

use crate::{CheckResult, DesignInput, MemberDesignReport};

/// Identifier of the buckling curve implemented here (GB 50017 Appendix D).
pub const BUCKLING_CURVE: &str = "b";

/// Curve-b coefficient `α1`, used for `λ_n ≤ 0.215`.
pub const ALPHA_1: f64 = 0.65;
/// Curve-b coefficient `α2`.
pub const ALPHA_2: f64 = 0.965;
/// Curve-b coefficient `α3`.
pub const ALPHA_3: f64 = 0.300;
/// Upper limit of the plateau branch of the curve.
pub const LAMBDA_N_LIMIT: f64 = 0.215;

/// Shear strength ratio from GB 50017 Table 4.4.1: `f_v = 0.58 f`.
pub const SHEAR_STRENGTH_RATIO: f64 = 0.58;

/// Default plastic adaptation factor about the major axis
/// (GB 50017-2017 clause 6.1.2, I-section).
pub const DEFAULT_GAMMA_X: f64 = 1.05;

/// Slenderness `λ = l_0 / i`.
///
/// `l_0` is the effective length \[m\], `i` the radius of gyration \[m\].
pub fn slenderness(l0: f64, i: f64) -> f64 {
    l0 / i
}

/// Radius of gyration `i = √(I/A)` \[m\] from a second moment of area \[m⁴\]
/// and an area \[m²\].
///
/// The section description stores second moments (`iy`, `iz`), not radii, so
/// this is the single place where the radius used for slenderness is derived.
#[must_use]
pub fn radius_of_gyration(second_moment: f64, area: f64) -> f64 {
    (second_moment / area).sqrt()
}

/// Normalized slenderness `λ_n = (λ/π)·√(f_y/E)` (GB 50017 Appendix D).
///
/// `f_y` is the nominal yield strength, **not** the design strength.
pub fn normalized_slenderness(lambda: f64, fy: f64, e: f64) -> f64 {
    lambda / std::f64::consts::PI * (fy / e).sqrt()
}

/// Stability coefficient `φ` for curve b (GB 50017-2017 Appendix D.0.1).
///
/// For `λ_n ≤ 0.215`:
///
/// ```text
/// φ = 1 − α1 λ_n²
/// ```
///
/// and for `λ_n > 0.215`:
///
/// ```text
/// φ = [α2 + α3 λ_n + λ_n² − √((α2 + α3 λ_n + λ_n²)² − 4 λ_n²)] / (2 λ_n²)
/// ```
///
/// with `α1 = 0.65`, `α2 = 0.965`, `α3 = 0.300`.
#[must_use]
pub fn buckling_coefficient(lambda_n: f64) -> f64 {
    if lambda_n <= LAMBDA_N_LIMIT {
        (1.0 - ALPHA_1 * lambda_n * lambda_n).clamp(0.0, 1.0)
    } else {
        let s = lambda_n * lambda_n;
        let b = ALPHA_2 + ALPHA_3 * lambda_n + s;
        let discriminant = (b * b - 4.0 * s).max(0.0);
        ((b - discriminant.sqrt()) / (2.0 * s)).clamp(0.0, 1.0)
    }
}

/// Design shear strength `f_v = 0.58 f` (GB 50017-2017 Table 4.4.1).
pub fn shear_strength(f: f64) -> f64 {
    SHEAR_STRENGTH_RATIO * f
}

pub(crate) fn check(input: &DesignInput) -> MemberDesignReport {
    let mut checks = vec![
        axial_tension(input),
        axial_compression_buckling(input),
        bending_major(input),
        shear(input),
        combined_axial_bending(input),
    ];

    let max_utilization = checks.iter().map(|c| c.utilization).fold(0.0_f64, f64::max);
    let governing = if max_utilization > 0.0 {
        checks.iter().position(|c| c.utilization == max_utilization)
    } else {
        None
    };
    if let Some(i) = governing {
        checks[i].governing = true;
    }

    MemberDesignReport {
        checks,
        max_utilization,
        governing,
    }
}

fn make(name: &'static str, demand: f64, capacity: f64, detail: String) -> CheckResult {
    CheckResult {
        name,
        utilization: demand / capacity,
        capacity,
        demand,
        governing: false,
        detail,
    }
}

/// Axial tension — GB 50017-2017 clause 7.1.1 (2003: 5.1.1).
///
/// ```text
/// σ = N / A_n ≤ f        utilisation = N / (A_n f)
/// ```
///
/// `N` is taken as `max(n, 0)`, so a compressive force makes this check
/// inactive (utilisation 0) rather than negative. `A_n` is the net area at
/// holes; the gross area is not substituted.
fn axial_tension(input: &DesignInput) -> CheckResult {
    let f = input.material.f;
    let demand = input.forces.n.max(0.0);
    let capacity = input.section.area_net * f;
    let util = demand / capacity;
    let detail = if input.forces.n < 0.0 {
        format!(
            "GB 50017-2017 7.1.1: N = {:.6e} N is compressive; tension check inactive",
            input.forces.n
        )
    } else {
        format!(
            "GB 50017-2017 7.1.1: N/(A_n f) = {:.6e}/({:.6e} x {:.6e}) = {util:.6}",
            demand, input.section.area_net, f
        )
    };
    make("axial_tension", demand, capacity, detail)
}

/// Axial compression with flexural buckling — GB 50017-2017 clause 7.2.1
/// (2003: 5.1.2), stability coefficient from Appendix D (2003: Appendix C).
///
/// ```text
/// N / (φ A f) ≤ 1
/// i_y = √(I_y / A)            i_z = √(I_z / A)
/// λ_y = μ_y L / i_y          λ_z = μ_z L / i_z
/// λ_n = (λ / π) √(f_y / E)
/// φ   = curve b (see buckling_coefficient)
/// ```
///
/// Both principal axes are evaluated and the smaller `φ` (the more slender
/// direction) governs. Assumptions: doubly symmetric section, no torsional or
/// flexural-torsional buckling, gross area `A`, and no local-buckling
/// reduction of `A` or `f`.
fn axial_compression_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let f = m.f;

    let iy = radius_of_gyration(s.iy, s.area);
    let iz = radius_of_gyration(s.iz, s.area);
    let lambda_y = slenderness(input.effective_length_factor[0] * input.length, iy);
    let lambda_z = slenderness(input.effective_length_factor[1] * input.length, iz);
    let lambda_n_y = normalized_slenderness(lambda_y, m.fy, m.e);
    let lambda_n_z = normalized_slenderness(lambda_z, m.fy, m.e);
    let phi_y = buckling_coefficient(lambda_n_y);
    let phi_z = buckling_coefficient(lambda_n_z);
    let (phi, axis) = if phi_y <= phi_z {
        (phi_y, "y")
    } else {
        (phi_z, "z")
    };

    let demand = (-input.forces.n).max(0.0);
    let capacity = phi * s.area * f;
    let util = demand / capacity;
    let detail = if input.forces.n > 0.0 {
        format!(
            "GB 50017-2017 7.2.1: N = {:.6e} N is tensile; compression check inactive",
            input.forces.n
        )
    } else {
        format!(
            "GB 50017-2017 7.2.1 + App. D curve {BUCKLING_CURVE}: \
             λ_y = {lambda_y:.6}, λ_z = {lambda_z:.6}, \
             λ_n,y = {lambda_n_y:.6}, λ_n,z = {lambda_n_z:.6}, \
             φ_y = {phi_y:.6}, φ_z = {phi_z:.6}, φ = {phi:.6} (axis {axis}); \
             N/(φ A f) = {:.6e}/({phi:.6} x {:.6e} x {:.6e}) = {util:.6}",
            demand, s.area, f
        )
    };
    make("axial_compression_buckling", demand, capacity, detail)
}

/// Major-axis bending strength — GB 50017-2017 clause 6.1.1 (2003: 4.1.1).
///
/// ```text
/// M_y / (γ_x W_y f) ≤ 1
/// ```
///
/// `γ_x` defaults to 1.05 (clause 6.1.2, I-sections) and is overridable through
/// [`DesignInput::gamma_x`]. Assumptions: compact section (no local buckling)
/// and **no lateral-torsional buckling** (clause 6.2 is not implemented).
/// Minor-axis bending is covered by the combined clause 8.1.1 check. `wy` is
/// the modulus to use per clause 6.1.1: full section for classes S1–S4,
/// effective section for S5, net section at a hole.
fn bending_major(input: &DesignInput) -> CheckResult {
    let f = input.material.f;
    let demand = input.forces.my.abs();
    let capacity = input.gamma_x * input.section.wy * f;
    let detail = format!(
        "GB 50017-2017 6.1.1: M_y/(γ_x W_y f) = {:.6e}/({:.4} x {:.6e} x {:.6e}) = {:.6}",
        demand,
        input.gamma_x,
        input.section.wy,
        f,
        demand / capacity
    );
    make("bending_major", demand, capacity, detail)
}

/// Shear — GB 50017-2017 clause 6.1.3 (2003: 4.1.2), web-area simplification.
///
/// ```text
/// V / (A_w f_v) ≤ 1
/// A_w = h_w t_w          f_v = 0.58 f
/// ```
///
/// The code's 6.1.3 expression is `τ = V S / (I t_w) ≤ f_v`. This crate uses
/// the average web stress `V/(h_w t_w)` instead, as specified for this stage.
/// **It is not equivalent**: the parabolic distribution means the 6.1.3 peak
/// is roughly 10–20 % higher for a rolled I-section, so this check is on the
/// unconservative side of the exact clause. The inputs here carry neither `S`
/// nor the section's `I` about the bending axis, so the exact form cannot be
/// evaluated. `A_w` should be chosen conservatively if this matters.
///
/// `V` is the resultant `√(v_y² + v_z²)`; the flanges' contribution to shear is
/// ignored, and weak-axis shear is not checked separately.
fn shear(input: &DesignInput) -> CheckResult {
    let f = input.material.f;
    let fv = shear_strength(f);
    let demand = input.forces.vy.hypot(input.forces.vz);
    let aw = input.section.web_area();
    let capacity = aw * fv;
    let detail = format!(
        "GB 50017-2017 6.1.3 (web-area simplification): V/(A_w f_v) = \
         {:.6e}/({:.6e} x {:.6e}) = {:.6}, A_w = h_w t_w = {:.6e} x {:.6e}",
        demand,
        aw,
        fv,
        demand / capacity,
        input.section.hw,
        input.section.tw
    );
    make("shear", demand, capacity, detail)
}

/// Combined axial force and biaxial bending, cross-section strength —
/// GB 50017-2017 clause 8.1.1 (2003: 5.2.1).
///
/// ```text
/// N/A_n + M_y/(γ_x W_y) + M_z/(γ_z W_z) ≤ f
/// utilisation = N/(A_n f) + M_y/(γ_x W_y f) + M_z/(γ_z W_z f)
/// ```
///
/// Clause 8.1.1 uses the **net** area and net moduli at the section. Set
/// `area_net == area` when there are no holes at the section (or the holes are
/// filled); `wy`/`wz` are likewise the moduli to use at that section. Signs are
/// taken by magnitude (worst fibre).
///
/// The result is dimensionless: `capacity = 1.0`, `demand` is the sum above.
/// Assumptions: **no second-order effects** and **no lateral-torsional
/// buckling**. The stability interaction of clause 8.2 (with `φ` and moment
/// amplification) is *not* implemented; the compression buckling check is a
/// separate, independent limit state.
fn combined_axial_bending(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let f = input.material.f;

    let axial_term = input.forces.n.abs() / (s.area_net * f);
    let bend_y_term = input.forces.my.abs() / (input.gamma_x * s.wy * f);
    let bend_z_term = input.forces.mz.abs() / (input.gamma_z * s.wz * f);
    let interaction = axial_term + bend_y_term + bend_z_term;

    let detail = format!(
        "GB 50017-2017 8.1.1: N/(A_n f) + M_y/(γ_x W_y f) + M_z/(γ_z W_z f) = \
         {axial_term:.6} + {bend_y_term:.6} + {bend_z_term:.6} = {interaction:.6} \
         (A_n = {:.6e}, no second-order effects, no LTB)",
        s.area_net
    );
    make("combined_axial_bending", interaction, 1.0, detail)
}
