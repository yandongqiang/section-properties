//! EN 1993-1-1:2005 *Design of steel structures — Part 1-1: General rules
//! and rules for buildings* — member checks (§6).
//!
//! # Implemented limit states
//!
//! | Check | Clause | Expression |
//! |-------|--------|------------|
//! | `axial_tension` | §6.2.3 | `N_Ed / N_t,Rd ≤ 1` |
//! | `axial_compression_buckling` | §6.3.1 | `N_Ed / (χ·A·f_yd) ≤ 1` |
//! | `bending_major` | §6.2.5 | `M_Ed / M_c,Rd ≤ 1` |
//! | `shear` | §6.2.6 | `V_Ed / V_c,Rd ≤ 3` |
//! | `combined_axial_bending` | §6.2.9.1 | `N/N_Rd + M_y/M_y,Rd + M_z/M_z,Rd ≤ 1` |
//! | `section_classification` | §5.5 | `max(b/t, h_w/t_w) / limit ≤ 1` |
//! | `lateral_torsional_buckling` | §6.3.2 | `M_Ed / (χ_LT·W_y·f_yd) ≤ 1` |
//!
//! # Partial safety factors
//!
//! | Factor | Value | Use |
//! |--------|-------|-----|
//! | γ_M0 | 1.0 | Resistance of cross-sections |
//! | γ_M1 | 1.0 | Resistance of members to instability |
//!
//! # Buckling curves
//!
//! Flexural buckling (Table 6.2) and LTB (Table 6.4) use the same
//! imperfection factors.  This implementation defaults to **curve b**
//! (α = 0.34) for flexural buckling and **curve c** (α_LT = 0.49) for
//! LTB, matching the recommended values for rolled I-sections in
//! EN 1993-1-1 Tables 6.2/6.4.
//!
//! # Units
//!
//! All inputs are SI (Pa, N, m, …) as provided by [`crate::DesignInput`].

use crate::{CheckResult, DesignInput, MemberDesignReport};

/// γ_M0 — resistance of cross-sections (EN 1993-1-1 §6.1(1)).
const GAMMA_M0: f64 = 1.0;

/// γ_M1 — resistance of members to instability (EN 1993-1-1 §6.1(1)).
const GAMMA_M1: f64 = 1.0;

/// Imperfection factor α for flexural buckling curve b (Table 6.2).
const ALPHA_BUCKLING: f64 = 0.34;

/// Imperfection factor α_LT for LTB curve c (Table 6.4).
const ALPHA_LT: f64 = 0.49;

/// Plateau length λ_LT,0 for rolled sections (§6.3.2.3(1)).
const LAMBDA_LT_0: f64 = 0.4;

/// Shear yield ratio: f_y / √3 (von Mises) ≈ 0.5774.
const SHEAR_FACTOR: f64 = 0.5773502691896258;

/// Run all implemented EN 1993-1-1 checks for `input`.
pub(crate) fn check(input: &DesignInput) -> MemberDesignReport {
    let mut checks = vec![
        axial_tension(input),
        axial_compression_buckling(input),
        bending_major(input),
        shear(input),
        combined_axial_bending(input),
        section_classification(input),
        lateral_torsional_buckling(input),
    ];

    let max_utilization = checks
        .iter()
        .map(|c| c.utilization)
        .fold(0.0_f64, f64::max);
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

/// Design yield strength `f_yd = f_y / γ_M0` (§6.2.1(2)).
fn fyd(fy: f64) -> f64 {
    fy / GAMMA_M0
}

/// Radius of gyration `i = √(I / A)`.
fn radius_of_gyration(i: f64, area: f64) -> f64 {
    (i / area).sqrt()
}

/// Member slenderness `λ = L / i`.
fn slenderness(length: f64, i: f64) -> f64 {
    length / i
}

/// Non-dimensional slenderness `λ̄ = (A·f_y / N_cr)^0.5 = λ / (π·√(E/f_y))`
/// (§6.3.1.2(1)).
fn nondim_slenderness(lambda: f64, fy: f64, e: f64) -> f64 {
    lambda / (std::f64::consts::PI * (e / fy).sqrt())
}

/// Reduction factor χ for flexural buckling (§6.3.1.2(1)):
///
/// ```text
/// Φ = 0.5·(1 + α·(λ̄ − 0.2) + λ̄²)
/// χ = 1 / (Φ + √(Φ² − λ̄²))   but  χ ≤ 1.0
/// ```
fn buckling_reduction(lambda_bar: f64, alpha: f64) -> f64 {
    if lambda_bar <= 0.2 {
        return 1.0;
    }
    let phi = 0.5 * (1.0 + alpha * (lambda_bar - 0.2) + lambda_bar * lambda_bar);
    let chi = 1.0 / (phi + (phi * phi - lambda_bar * lambda_bar).max(0.0).sqrt());
    chi.min(1.0)
}

/// Reduction factor χ_LT for lateral-torsional buckling (§6.3.2.3(1)):
///
/// ```text
/// Φ_LT = 0.5·(1 + α_LT·(λ̄_LT − λ_LT,0) + λ̄_LT²)
/// χ_LT = 1 / (Φ_LT + √(Φ_LT² − λ̄_LT²))   but  χ_LT ≤ 1.0
/// ```
fn ltb_reduction(lambda_lt_bar: f64, alpha_lt: f64) -> f64 {
    let phi_lt =
        0.5 * (1.0 + alpha_lt * (lambda_lt_bar - LAMBDA_LT_0) + lambda_lt_bar * lambda_lt_bar);
    let chi_lt = 1.0 / (phi_lt + (phi_lt * phi_lt - lambda_lt_bar * lambda_lt_bar).max(0.0).sqrt());
    chi_lt.min(1.0)
}

/// Axial tension — EN 1993-1-1 §6.2.3(2).
///
/// ```text
/// N_Ed / N_t,Rd ≤ 1     N_t,Rd = A_net · f_yd / γ_M0
/// ```
fn axial_tension(input: &DesignInput) -> CheckResult {
    let f = fyd(input.material.fy);
    let demand = input.forces.n.max(0.0);
    let capacity = input.section.area_net * f;
    let detail = if input.forces.n < 0.0 {
        format!(
            "EN 1993-1-1 6.2.3: N_Ed = {:.6e} N is compressive; tension check inactive",
            input.forces.n
        )
    } else {
        format!(
            "EN 1993-1-1 6.2.3: N_Ed/(A_net·f_yd) = {:.6e}/({:.6e} \u{00d7} {:.6e}) = {:.6}",
            demand,
            input.section.area_net,
            f,
            demand / capacity
        )
    };
    make("axial_tension", demand, capacity, detail)
}

/// Axial compression with flexural buckling — EN 1993-1-1 §6.3.1.1(1).
///
/// ```text
/// N_Ed / (χ·A·f_yd) ≤ 1
/// λ̄ = λ / (π·√(E/f_y))    χ from curve b (α = 0.34)
/// ```
fn axial_compression_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let f = fyd(m.fy);

    let iy = radius_of_gyration(s.iy, s.area);
    let iz = radius_of_gyration(s.iz, s.area);
    let lambda_y = slenderness(input.effective_length_factor[0] * input.length, iy);
    let lambda_z = slenderness(input.effective_length_factor[1] * input.length, iz);
    let lbar_y = nondim_slenderness(lambda_y, m.fy, m.e);
    let lbar_z = nondim_slenderness(lambda_z, m.fy, m.e);

    let chi_y = buckling_reduction(lbar_y, ALPHA_BUCKLING);
    let chi_z = buckling_reduction(lbar_z, ALPHA_BUCKLING);
    let chi = chi_y.min(chi_z);

    let demand = (-input.forces.n).max(0.0);
    let capacity = chi * s.area * f;
    let detail = if input.forces.n >= 0.0 {
        format!(
            "EN 1993-1-1 6.3.1: N_Ed = {:.6e} N is tensile; compression check inactive",
            input.forces.n
        )
    } else {
        format!(
            "EN 1993-1-1 6.3.1: N_Ed/(\u{03c7}\u{00b7}A\u{00b7}f_yd) = {:.6e}/({:.4}\u{00d7}{:.6e}\u{00d7}{:.6e}) = {:.6}; \
             \u{03bb}\u{0304}_y={:.4}, \u{03bb}\u{0304}_z={:.4}, \u{03c7}={:.4}",
            demand, chi, s.area, f, demand / capacity, lbar_y, lbar_z, chi
        )
    };
    make("axial_compression_buckling", demand, capacity, detail)
}

/// Bending about the major axis — EN 1993-1-1 §6.2.5(2).
///
/// ```text
/// M_Ed / M_c,Rd ≤ 1     M_c,Rd = W_y · f_yd / γ_M0
/// ```
fn bending_major(input: &DesignInput) -> CheckResult {
    let f = fyd(input.material.fy);
    let demand = input.forces.my.abs();
    let capacity = input.section.wy * f;
    let detail = format!(
        "EN 1993-1-1 6.2.5: M_Ed/(W_y\u{00b7}f_yd) = {:.6e}/({:.6e}\u{00d7}{:.6e}) = {:.6}",
        demand,
        input.section.wy,
        f,
        demand / capacity
    );
    make("bending_major", demand, capacity, detail)
}

/// Shear — EN 1993-1-1 §6.2.6(2).
///
/// ```text
/// V_Ed / V_c,Rd ≤ 1     V_c,Rd = A_v · (f_y / √3) / γ_M0
/// ```
///
/// `A_v` is the shear area.  For I-sections loaded parallel to the web,
/// `A_v ≈ A − 2·b_f·t_f + (t_w + 2·r)·t_f`, but since `SteelSection` does
/// not store the root radius, we approximate `A_v = max(A_v, η·h_w·t_w)`
/// with `η = 1.0` (§6.2.6(3)), falling back to the full area for solid
/// sections.
fn shear(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let f = fyd(input.material.fy);
    let av = if s.bf > 0.0 && s.tf > 0.0 {
        let av_approx = s.area - 2.0 * s.bf * s.tf;
        av_approx.max(s.hw * s.tw)
    } else {
        s.area
    };
    let demand = input.forces.vy.abs().max(input.forces.vz.abs());
    let capacity = av * SHEAR_FACTOR * f;
    let detail = format!(
        "EN 1993-1-1 6.2.6: V_Ed/(A_v\u{00b7}f_y/\u{221a}3) = {:.6e}/({:.6e}\u{00d7}{:.6e}\u{00d7}{:.6e}) = {:.6}; A_v={:.6e}",
        demand, av, SHEAR_FACTOR, f, demand / capacity, av
    );
    make("shear", demand, capacity, detail)
}

/// Combined axial + bending — EN 1993-1-1 §6.2.9.1(1) (linear interaction,
/// Class 1–3 sections).
///
/// ```text
/// N_Ed/N_Rd + M_y,Ed/M_y,Rd + M_z,Ed/M_z,Rd ≤ 1
/// N_Rd = A·f_yd     M_y,Rd = W_y·f_yd     M_z,Rd = W_z·f_yd
/// ```
fn combined_axial_bending(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let f = fyd(input.material.fy);
    let n_rd = s.area * f;
    let my_rd = s.wy * f;
    let mz_rd = s.wz * f;
    let n_term = input.forces.n.abs() / n_rd;
    let my_term = input.forces.my.abs() / my_rd;
    let mz_term = input.forces.mz.abs() / mz_rd;
    let demand = n_term + my_term + mz_term;
    let capacity = 1.0;
    let detail = format!(
        "EN 1993-1-1 6.2.9.1: |N|/N_Rd + |M_y|/M_y,Rd + |M_z|/M_z,Rd = {:.6} + {:.6} + {:.6} = {:.6}",
        n_term, my_term, mz_term, demand
    );
    make("combined_axial_bending", demand, capacity, detail)
}

/// Section classification — EN 1993-1-1 §5.5 (Table 5.2).
///
/// For I-sections in bending about the major axis:
///
/// ```text
/// ε = √(235 / f_y)        [f_y in MPa]
/// Flange:  c/t_f ≤ 9·ε (Class 1) ≤ 10·ε (Class 2) ≤ 14·ε (Class 3)
/// Web:     h_w/t_w ≤ 72·ε (Class 1) ≤ 83·ε (Class 2) ≤ 124·ε (Class 3)
/// ```
///
/// The utilization is `max(c/t_f / (9·ε), h_w/t_w / (72·ε))`, i.e. the
/// ratio against the Class 1 limit.  A value > 1 means the section is not
/// Class 1 (plastic design not permitted without further checks).
fn section_classification(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let fy_mpa = input.material.fy / 1e6;
    let eps = (235.0 / fy_mpa).sqrt();

    let flange_ratio = if s.tf > 0.0 && s.bf > 0.0 {
        s.bf / s.tf
    } else {
        0.0
    };
    let web_ratio = if s.tw > 0.0 && s.hw > 0.0 {
        s.hw / s.tw
    } else {
        0.0
    };

    let flange_limit = 9.0 * eps;
    let web_limit = 72.0 * eps;

    let flange_util = flange_ratio / flange_limit;
    let web_util = web_ratio / web_limit;
    let demand = flange_util.max(web_util);
    let capacity = 1.0;
    let detail = format!(
        "EN 1993-1-1 5.5: \u{03b5}={:.4}; flange c/t_f={:.2}/({:.2})={:.4}; web h_w/t_w={:.2}/({:.2})={:.4}; Class 1 limit",
        eps, flange_ratio, flange_limit, flange_util, web_ratio, web_limit, web_util
    );
    make("section_classification", demand, capacity, detail)
}

/// Lateral-torsional buckling — EN 1993-1-1 §6.3.2.1(1).
///
/// ```text
/// M_Ed / M_b,Rd ≤ 1     M_b,Rd = χ_LT · W_y · f_yd / γ_M1
/// λ̄_LT = √(W_y · f_y / M_cr)
/// ```
///
/// `M_cr` (elastic critical moment) is approximated for a simply supported
/// I-beam under uniform moment:
///
/// ```text
/// M_cr = (π / L) · √(E·I_z · G·J + (π·E/L)² · I_z · I_w)
/// ```
fn lateral_torsional_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let f = fyd(m.fy);
    let l = input.lateral_brace_length.max(input.length);

    let demand = input.forces.my.abs();
    let capacity_elastic = s.wy * f;

    if s.j <= 0.0 || s.iw <= 0.0 || l <= 0.0 {
        let detail = format!(
            "EN 1993-1-1 6.3.2: J or I_w not available; LTB check inactive (M_Ed = {:.6e})",
            demand
        );
        return make("lateral_torsional_buckling", 0.0, capacity_elastic, detail);
    }

    let g = m.g;
    let pi = std::f64::consts::PI;
    let m_cr = (pi / l)
        * (m.e * s.iz * g * s.j + (pi * m.e / l).powi(2) * s.iz * s.iw).sqrt();

    if m_cr <= 0.0 {
        let detail = "EN 1993-1-1 6.3.2: M_cr \u{2264} 0; LTB check inactive".to_string();
        return make("lateral_torsional_buckling", 0.0, capacity_elastic, detail);
    }

    let lambda_lt_bar = (s.wy * m.fy / m_cr).sqrt();
    let chi_lt = ltb_reduction(lambda_lt_bar, ALPHA_LT);
    let capacity = chi_lt * capacity_elastic;

    let detail = format!(
        "EN 1993-1-1 6.3.2: M_Ed/(\u{03c7}_LT\u{00b7}W_y\u{00b7}f_yd) = {:.6e}/({:.4}\u{00d7}{:.6e}\u{00d7}{:.6e}) = {:.6}; \u{03bb}\u{0304}_LT={:.4}, M_cr={:.6e}",
        demand, chi_lt, s.wy, f, demand / capacity, lambda_lt_bar, m_cr
    );
    make("lateral_torsional_buckling", demand, capacity, detail)
}
