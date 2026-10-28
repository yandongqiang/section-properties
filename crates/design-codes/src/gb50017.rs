//! GB 50017-2017 member checks implemented by this crate.
//!
//! # Implemented checks
//!
//! | Name | Clause (2017 / 2003) | Expression |
//! |---|---|---|
//! | `axial_tension` | 7.1.1 / 5.1.1 | `N / (A_n f) ≤ 1` |
//! | `axial_compression_buckling` | 7.2.1 / 5.1.2 + App. D / C | `N / (φ A f) ≤ 1` |
//! | `bending_major` | 6.1.1 / 4.1.1 | `M_y / (γ_x W_y f) ≤ 1` |
//! | `shear` | 6.1.3 / 4.1.2 | `V·S / (I t_w) ≤ f_v` (**peak** web stress) |
//! | `combined_axial_bending` | 8.1.1 / 5.2.1 | `N/A_n + M_y/(γ_x W_y) + M_z/(γ_z W_z) ≤ f` |
//! | `local_buckling` | 5.4 / — | `max(b/t, h_w/t_w) / limit ≤ 1` (section classification) |
//! | `lateral_torsional_buckling` | 6.2 / 4.2.2 + App. B / C | `M_y / (φ_b W_y f) ≤ 1` |
//! | `web_shear_buckling` | 6.4 / — | `τ / τ_cr ≤ 1` (elastic shear buckling) |
//! | `second_order_stability` | 8.2 / 5.2.2 | `N/A_n + α·M_y/(γ_x W_y) + α·M_z/(γ_z W_z) ≤ f` |
//!
//! Only buckling **curve b** is implemented for axial compression (see
//! [`ALPHA_1`]). The clause numbers are those of GB 50017-2017; the 2003
//! equivalents are given because many design offices still quote them.
//!
//! The shear check is clause 6.1.3's **peak** web stress. It used to be the
//! average-web simplification `V / (A_w·f_v)`, which is not what 6.1.3 says and
//! has been removed — see [`shear`] for exactly how the two relate and which
//! one is conservative for which shape.
//!
//! # What these checks assume
//!
//! The section is doubly symmetric, and forces are already factored design
//! values. [`shear`] adds three of its own, all recorded on that function:
//! `f_v = 0.58 f` is an **approximation** of a tabulated value (see
//! [`shear_strength`]), the strong-axis form is applied to the *resultant* of
//! both shear components, and a web is **required** — a section without one
//! cannot be described to this crate.
//!
//! The local-buckling check classifies the section but does **not** compute an
//! effective section for class 4; the lateral-torsional buckling check uses a
//! uniform-moment `C_1 = 1.0` which is the most conservative case; the
//! second-order check amplifies moments by `α = 1/(1 − N/N_cr)` and is inactive
//! for tension. See the crate-level "limit states NOT implemented" list before
//! relying on a report.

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

/// Shear strength ratio from GB 50017-2017 Table 4.4.1: `f_v = 0.58 f`.
///
/// # This is an approximation of a *tabulated* value, not the tabulated value
///
/// GB 50017-2017 clause 4.4.1 sends you to **Table 4.4.1**, and that table
/// publishes the shear design strength `f_v` in its **own column**, separately
/// from `f` — so `f_v` is *not defined* as `0.58 f`; the two only happen to be
/// close. [`TABLE_4_4_1`] transcribes the table's `(f, f_v)` pairs so the size
/// of the gap is auditable rather than asserted:
///
/// * `0.58·f` is **above** the tabulated `f_v` in **18 of the 21 rows**, by up
///   to **1.94 %** (Q345, `t` = 40–63 mm: `0.58·290 = 168.2` vs `165`);
/// * it is **below** the tabulated `f_v` in 3 rows, by at most **0.92 %**
///   (Q235, `t` = 16–40 mm: `0.58·205 = 118.9` vs `120`).
///
/// **Decision: the crate keeps `0.58 f`, as an explicit assumption.** The tabulated
/// value *does* differ, but [`SteelMaterial`] carries neither the steel grade
/// nor the plate thickness, so **no row of the table can be selected from the
/// input**; a lookup that silently missed would be a worse failure than a
/// documented 2 % approximation. Two things bound the residual:
///
/// * the approximation is only ever applied to `f` as given, so a caller that
///   passes a Table 4.4.1 `f` is within the ±1.94 % above — this is a real
///   (small) unconservatism and is recorded as such in the crate docs;
/// * the adapter in `viewport-poc` does **not** pass a table `f`: it derives
///   `f = fy / 1.15`, which is 1.6–5.0 % *below* the tabulated value, so the
///   derived `f_v = 0.58·f` lands 0.6–5.2 % *below* the tabulated `f_v` —
///   conservative for every grade the catalogue offers.
///
/// The bound is pinned by `tabulated_shear_strengths_bound_the_058_assumption`
/// so the transcription cannot silently rot.
pub const SHEAR_STRENGTH_RATIO: f64 = 0.58;

/// GB 50017-2017 Table 4.4.1 — `(grade, t ≤ mm, next band from mm, f, f_v)`
/// in N/mm².
///
/// The two strength columns only; the yield / tensile / bearing columns are
/// not used by any implemented check.  The third field is the lower bound of
/// the *next* thickness band (∞ for the last row of a grade), so the rows
/// tile the table's thickness range.  Transcribed from the code's Table 4.4.1
/// ("钢材的设计用强度指标") and exposed so [`SHEAR_STRENGTH_RATIO`]'s residual
/// can be checked instead of trusted.
pub const TABLE_4_4_1: [(&str, f64, f64, f64, f64); 21] = [
    ("Q235", 16.0, 40.0, 215.0, 125.0),
    ("Q235", 40.0, 100.0, 205.0, 120.0),
    ("Q235", 100.0, f64::INFINITY, 200.0, 115.0),
    ("Q345", 16.0, 40.0, 305.0, 175.0),
    ("Q345", 40.0, 63.0, 295.0, 170.0),
    ("Q345", 63.0, 80.0, 290.0, 165.0),
    ("Q345", 80.0, 100.0, 280.0, 160.0),
    ("Q345", 100.0, f64::INFINITY, 270.0, 155.0),
    ("Q390", 16.0, 40.0, 345.0, 200.0),
    ("Q390", 40.0, 63.0, 330.0, 190.0),
    ("Q390", 63.0, 100.0, 310.0, 180.0),
    ("Q390", 100.0, f64::INFINITY, 295.0, 170.0),
    ("Q420", 16.0, 40.0, 375.0, 215.0),
    ("Q420", 40.0, 63.0, 355.0, 205.0),
    ("Q420", 63.0, 100.0, 320.0, 185.0),
    ("Q420", 100.0, f64::INFINITY, 305.0, 175.0),
    ("Q460", 16.0, 40.0, 410.0, 235.0),
    ("Q460", 40.0, 63.0, 390.0, 225.0),
    ("Q460", 63.0, 80.0, 355.0, 205.0),
    ("Q460", 80.0, 100.0, 340.0, 195.0),
    ("Q460", 100.0, f64::INFINITY, 325.0, 185.0),
];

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

/// Design shear strength `f_v = 0.58 f`.
///
/// **Assumption, not the tabulated value** — see [`SHEAR_STRENGTH_RATIO`] and
/// [`TABLE_4_4_1`]: GB 50017-2017 Table 4.4.1 tabulates `f_v` separately and it
/// differs from `0.58 f` by −0.92 % … +1.94 %.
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
        local_buckling(input),
        lateral_torsional_buckling(input),
        web_shear_buckling(input),
        second_order_stability(input),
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

/// Shear — GB 50017-2017 clause 6.1.3 (2003: 4.1.2), **peak web stress**.
///
/// ```text
/// τ = V·S / (I·t_w) ≤ f_v        utilisation = τ / f_v
/// ```
///
/// with
///
/// * `V` the resultant `√(v_y² + v_z²)`,
/// * `S` the **static moment of area on one side of the neutral axis**
///   (`SteelSection::sy`), in m³,
/// * `I` the second moment about the bending axis (`SteelSection::iy`), m⁴,
/// * `t_w` the web thickness, and `f_v = 0.58 f` (see [`shear_strength`] for
///   why that is an assumption rather than the tabulated value).
///
/// # This replaces the average-web form
///
/// The form this crate used to check was `V / (A_w·f_v)` — the **average** web
/// stress, which is not clause 6.1.3. It has been removed rather than kept
/// alongside, because two shear numbers for one member is how an unconservative
/// one survives review. For the record, the removed form is still a well-known
/// engineering approximation and its relationship to this one is exact:
///
/// ```text
/// τ_peak / (V / A_w) = S·A_w / (I·t_w) = S·h_w / I
/// ```
///
/// where `A_w = h_w·t_w`. That ratio is a property of the shape, and it is
/// always **at least 1** — the peak cannot be below the average the removed
/// form reported — but how far above 1 it is depends on the shape:
///
/// * a **solid rectangle** gives `S·h_w/I = b·h²/8 · h / (b·h³/12) = 1.5`, so
///   the old form understated the peak by **50 %**: `τ = 1.5·V/A` is the
///   classic result and the old `V/A` was simply the wrong form;
/// * a **rolled I-section** gives about **1.05** (measured 1.0475 for an
///   IPE300, 1.0554 for an I 300×150×7×10) and a **box** about **1.06**
///   (1.0638 for an SHS 100×100×5) — there the flanges carry roughly a fifth
///   of the shear, so `A_w = h_w·t_w` (which charges all of `V` to the web)
///   is already close to the true peak and the two forms nearly agree.
///
/// So the peak form is never less demanding than the one it replaced, and it
/// is dramatically more demanding for the solid sections — which is exactly
/// where the removed average form was the wrong expression.
///
/// # Assumptions and limits
///
/// * **Strong-axis form applied to the shear resultant.** Clause 6.1.3 states
///   the check for vertical (strong-axis) shear. `V` here is the resultant of
///   both shear components, paired with the **major**-axis `S`, `I` and `t_w` —
///   the same pairing the removed average form used. Weak-axis shear is
///   **not** evaluated separately (GB gives no clause 6.1.3 equivalent for an
///   I-section's weak axis, where the flanges act as the resisting webs).
/// * **No web, no check.** `t_w`, `S` and `I` are required inputs, so a shape
///   with no web cannot be described to this crate at all
///   ([`DesignError::NonPositive`]). It is the adapter's job to refuse such a
///   section with a specific reason — never to substitute `A_w = A`.
/// * **No web local buckling / shear buckling.** `f_v` is used as tabulated; a
///   stiffened or slender web's post-buckling strength (GB 50017-2017 clause
///   6.4, 7.4) is not implemented.
/// * `demand` and `capacity` are **stresses** (Pa), not forces: this is
///   literally the clause's inequality.
fn shear(input: &DesignInput) -> CheckResult {
    let f = input.material.f;
    let fv = shear_strength(f);
    let s = &input.section;
    let v = input.forces.vy.hypot(input.forces.vz);
    let tau = v * s.sy / (s.iy * s.tw);
    let detail = format!(
        "GB 50017-2017 6.1.3 (peak web stress): τ = V·S/(I·t_w) = \
         {:.6e}·{:.6e}/({:.6e}·{:.6e}) = {:.6e} Pa ≤ f_v = {:.6e} Pa \
         (f_v = {:.2}f); utilisation = {:.6}",
        v,
        s.sy,
        s.iy,
        s.tw,
        tau,
        fv,
        SHEAR_STRENGTH_RATIO,
        tau / fv
    );
    make("shear", tau, fv, detail)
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
/// Assumptions: this is the cross-section interaction of clause 8.1.1 — no
/// second-order amplification (see [`second_order_stability`]) and no
/// lateral-torsional buckling reduction (see [`lateral_torsional_buckling`]).
/// The compression buckling check is a separate, independent limit state.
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
         (A_n = {:.6e}, cross-section interaction, no second-order amplification, no LTB reduction)",
        s.area_net
    );
    make("combined_axial_bending", interaction, 1.0, detail)
}

// ── Local buckling / section classification ─────────────────────────────

/// Steel grade normalisation factor `√(235/f_y)` — the `f_y`-dependent
/// multiplier in every width-to-thickness limit of GB 50017-2017 clause 5.4.
///
/// `f_y` is in Pa; the result is dimensionless. For Q235 (`f_y = 235 MPa`)
/// the factor is exactly 1.0.
fn grade_factor(fy: f64) -> f64 {
    (235.0e6 / fy).sqrt()
}

/// Flange width-to-thickness limits for an outstand element in uniform
/// compression (GB 50017-2017 Table 5.4, class 1/2/3), as multiples of
/// `√(235/f_y)`.
const FLANGE_LIMIT_C1: f64 = 9.0;
const FLANGE_LIMIT_C2: f64 = 10.0;
const FLANGE_LIMIT_C3: f64 = 15.0;

/// Web height-to-thickness limits for an internal element in bending
/// (GB 50017-2017 Table 5.4, class 1/2/3), as multiples of `√(235/f_y)`.
const WEB_LIMIT_C1: f64 = 65.0;
const WEB_LIMIT_C2: f64 = 80.0;
const WEB_LIMIT_C3: f64 = 150.0;

/// Local buckling / section classification — GB 50017-2017 clause 5.4.
///
/// Classifies the section into classes S1–S4 based on the flange outstand
/// `b_f/t_f` and the web `h_w/t_w`, and reports the largest normalised
/// width-to-thickness ratio as the utilisation. The class-3 limit is the
/// reference: a utilisation of 1.0 means the section is exactly at the class
/// 3 / class 4 boundary (slender).
///
/// ```text
/// utilisation = max( (b_f/t_f) / (15·√(235/f_y)), (h_w/t_w) / (150·√(235/f_y)) )
/// ```
///
/// When `b_f` or `t_f` is zero (no flanges — circle, tube, triangle), only the
/// web ratio is checked. When both are zero the check is inactive.
///
/// **No effective section is computed** for class 4: the caller must supply
/// the effective area/moduli when the section is slender. See the crate-level
/// scope list.
fn local_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let gf = grade_factor(input.material.fy);

    let flange_ratio = if s.bf > 0.0 && s.tf > 0.0 {
        Some(s.bf / s.tf)
    } else {
        None
    };
    let web_ratio = s.hw / s.tw;

    let flange_limit = FLANGE_LIMIT_C3 * gf;
    let web_limit = WEB_LIMIT_C3 * gf;

    let flange_util = flange_ratio.map(|r| r / flange_limit);
    let web_util = web_ratio / web_limit;

    let (demand, capacity, detail) = match flange_util {
        Some(fu) => {
            let max_util = fu.max(web_util);
            let detail = format!(
                "GB 50017-2017 5.4: b_f/t_f = {:.4}/{:.4} = {:.4} (limit 15√(235/f_y) = {:.4}), \
                 h_w/t_w = {:.4}/{:.4} = {:.4} (limit 150√(235/f_y) = {:.4}); \
                 class {} — utilisation = {:.6}{}",
                s.bf,
                s.tf,
                s.bf / s.tf,
                flange_limit,
                s.hw,
                s.tw,
                web_ratio,
                web_limit,
                section_class(fu, web_util),
                max_util,
                if max_util > 1.0 {
                    " (class 4 / slender — no effective section computed)"
                } else {
                    ""
                },
            );
            (max_util, 1.0, detail)
        }
        None => {
            let detail = format!(
                "GB 50017-2017 5.4: no flange (b_f = 0); h_w/t_w = {:.4}/{:.4} = {:.4} \
                 (limit 150√(235/f_y) = {:.4}); class {} — utilisation = {:.6}",
                s.hw,
                s.tw,
                web_ratio,
                web_limit,
                section_class(0.0, web_util),
                web_util,
            );
            (web_util, 1.0, detail)
        }
    };
    make("local_buckling", demand, capacity, detail)
}

/// Determine the section class (1–4) from the flange and web utilisation
/// ratios (each ratio is `actual / class_3_limit`).
fn section_class(flange_util: f64, web_util: f64) -> u8 {
    let gf_flange = |limit: f64| flange_util <= limit / FLANGE_LIMIT_C3;
    let gf_web = |limit: f64| web_util <= limit / WEB_LIMIT_C3;
    if gf_flange(FLANGE_LIMIT_C1) && gf_web(WEB_LIMIT_C1) {
        1
    } else if gf_flange(FLANGE_LIMIT_C2) && gf_web(WEB_LIMIT_C2) {
        2
    } else if gf_flange(FLANGE_LIMIT_C3) && gf_web(WEB_LIMIT_C3) {
        3
    } else {
        4
    }
}

// ── Lateral-torsional buckling ──────────────────────────────────────────

/// Lateral-torsional buckling of an unrestrained beam —
/// GB 50017-2017 clause 6.2 (2003: 4.2.2) + Appendix B (2003: Appendix C).
///
/// ```text
/// M_y / (φ_b · W_y · f) ≤ 1
/// ```
///
/// with the elastic critical moment (uniform-moment case, `C_1 = 1.0`):
///
/// ```text
/// M_cr = (π²EI_y / l²) · √(I_w/I_y + l²GJ / (π²EI_y))
/// λ_b  = √(γ_x · W_y · f_y / M_cr)
/// ```
///
/// and the overall stability coefficient `φ_b` (Appendix B):
///
/// ```text
/// φ_b = 1.0                        λ_b ≤ 0.6
/// φ_b = 1.07 − 0.282/λ_b           0.6 < λ_b ≤ 1.0  (clamped to 1.0)
/// φ_b = 1/λ_b²                     λ_b > 1.0
/// ```
///
/// `C_1 = 1.0` is the **uniform-moment** case — the most conservative
/// value; actual load patterns have `C_1 > 1.0` and a higher `M_cr`.
///
/// When `J = 0` (torsion constant not provided), the check is inactive.
fn lateral_torsional_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let f = m.f;
    let l = input.lateral_brace_length;

    if s.j <= 0.0 {
        return make(
            "lateral_torsional_buckling",
            0.0,
            1.0,
            "GB 50017-2017 6.2: J = 0 (torsion constant not provided); LTB check inactive"
                .to_string(),
        );
    }

    let pi2 = std::f64::consts::PI * std::f64::consts::PI;
    let e_iy = m.e * s.iy;
    let g_j = m.g * s.j;
    let iw_over_iy = s.iw / s.iy;
    let l2_gj_over_pi2_eiy = l * l * g_j / (pi2 * e_iy);
    let m_cr = (pi2 * e_iy / (l * l)) * (iw_over_iy + l2_gj_over_pi2_eiy).sqrt();

    let lambda_b = (input.gamma_x * s.wy * m.fy / m_cr).sqrt();
    let phi_b = overall_stability_coefficient(lambda_b);

    let demand = input.forces.my.abs();
    let capacity = phi_b * s.wy * f;
    let util = demand / capacity;

    let detail = format!(
        "GB 50017-2017 6.2 + App. B: M_cr = (π²EI_y/l²)·√(I_w/I_y + l²GJ/(π²EI_y)) = \
         {:.6e} N·m (C_1 = 1.0, l = {:.4} m), λ_b = {:.6}, φ_b = {:.6}; \
         M_y/(φ_b W_y f) = {:.6e}/({:.6} x {:.6e} x {:.6e}) = {util:.6}",
        m_cr, l, lambda_b, phi_b, demand, phi_b, s.wy, f,
    );
    make("lateral_torsional_buckling", demand, capacity, detail)
}

/// Overall stability coefficient `φ_b` for lateral-torsional buckling
/// (GB 50017-2017 Appendix B).
///
/// ```text
/// φ_b = 1.0                  λ_b ≤ 0.6
/// φ_b = 1.07 − 0.282/λ_b     0.6 < λ_b ≤ 1.0  (clamped to 1.0)
/// φ_b = 1/λ_b²               λ_b > 1.0
/// ```
#[must_use]
pub fn overall_stability_coefficient(lambda_b: f64) -> f64 {
    if lambda_b <= 0.6 {
        1.0
    } else if lambda_b <= 1.0 {
        (1.07 - 0.282 / lambda_b).clamp(0.0, 1.0)
    } else {
        1.0 / (lambda_b * lambda_b)
    }
}

// ── Web shear buckling ──────────────────────────────────────────────────

/// Web shear buckling — GB 50017-2017 clause 6.4.
///
/// ```text
/// τ / τ_cr ≤ 1
/// ```
///
/// with the elastic critical shear stress of the web panel:
///
/// ```text
/// τ_cr = k_v · π²E / (12(1−ν²)) · (t_w/h_w)²
/// ```
///
/// and the buckling coefficient:
///
/// ```text
/// k_v = 5.34                          no stiffeners (a = 0 or a = ∞)
/// k_v = 5.34 + 4.0/(a/h_w)²           a/h_w ≤ 1.0  (short panel)
/// k_v = 5.34 + 4.0·(h_w/a)²           a/h_w > 1.0  (long panel)
/// ```
///
/// `ν` is derived from `E` and `G`: `ν = E/(2G) − 1`.
///
/// `τ` is the same peak web shear stress as the clause 6.1.3 check
/// (`V·S/(I·t_w)`). When the web is compact (`h_w/t_w` small), `τ_cr` is much
/// larger than `f_v` and the 6.1.3 check governs; this check becomes critical
/// only for slender webs.
fn web_shear_buckling(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let pi2 = std::f64::consts::PI * std::f64::consts::PI;

    let v = input.forces.vy.hypot(input.forces.vz);
    let tau = v * s.sy / (s.iy * s.tw);

    let nu = m.e / (2.0 * m.g) - 1.0;
    let a = input.stiffener_spacing;
    let k_v = if a <= 0.0 {
        5.34
    } else {
        let a_over_hw = a / s.hw;
        if a_over_hw <= 1.0 {
            5.34 + 4.0 / (a_over_hw * a_over_hw)
        } else {
            5.34 + 4.0 * (s.hw / a) * (s.hw / a)
        }
    };
    let tau_cr = k_v * pi2 * m.e / (12.0 * (1.0 - nu * nu)) * (s.tw / s.hw) * (s.tw / s.hw);

    let util = tau / tau_cr;
    let detail = format!(
        "GB 50017-2017 6.4: τ = V·S/(I·t_w) = {:.6e} Pa, \
         τ_cr = k_v·π²E/(12(1−ν²))·(t_w/h_w)² = {:.6} x π² x {:.6e}/(12(1−{:.4}²)) x ({:.6e}/{:.6e})² = {:.6e} Pa \
         (k_v = {:.4}, a = {}, ν = {:.4}); utilisation = {:.6}",
        tau,
        k_v,
        m.e,
        nu,
        s.tw,
        s.hw,
        tau_cr,
        k_v,
        if a <= 0.0 {
            "no stiffeners".to_string()
        } else {
            format!("{:.4} m", a)
        },
        nu,
        util,
    );
    make("web_shear_buckling", tau, tau_cr, detail)
}

// ── Second-order stability ──────────────────────────────────────────────

/// Second-order stability — GB 50017-2017 clause 8.2 (2003: 5.2.2).
///
/// The cross-section interaction of clause 8.1.1 with the bending moments
/// amplified by the second-order factor `α`:
///
/// ```text
/// N_cr = π²EI / L_0²           (Euler critical load, min of both axes)
/// α    = 1 / (1 − N/N_cr)      (amplification, compression only)
/// N/A_n + α·M_y/(γ_x·W_y) + α·M_z/(γ_z·W_z) ≤ f
/// ```
///
/// When `N ≥ 0` (tension or zero), `α = 1.0` and the check reduces to the
/// 8.1.1 cross-section interaction — it returns zero utilisation to avoid
/// duplicating [`combined_axial_bending`]. When `|N| ≥ N_cr` the member is
/// unstable and the utilisation is set to infinity (reported as a very large
/// number).
fn second_order_stability(input: &DesignInput) -> CheckResult {
    let s = &input.section;
    let m = &input.material;
    let f = m.f;
    let pi2 = std::f64::consts::PI * std::f64::consts::PI;

    let n = input.forces.n;
    if n >= 0.0 {
        return make(
            "second_order_stability",
            0.0,
            1.0,
            "GB 50017-2017 8.2: N ≥ 0 (tension or zero); no second-order effect, \
             cross-section interaction (8.1.1) governs"
                .to_string(),
        );
    }

    let l0_y = input.effective_length_factor[0] * input.length;
    let l0_z = input.effective_length_factor[1] * input.length;
    let n_cr_y = pi2 * m.e * s.iy / (l0_y * l0_y);
    let n_cr_z = pi2 * m.e * s.iz / (l0_z * l0_z);
    let n_cr = n_cr_y.min(n_cr_z);

    let n_abs = n.abs();
    if n_abs >= n_cr {
        let detail = format!(
            "GB 50017-2017 8.2: |N| = {:.6e} ≥ N_cr = {:.6e} (N_cr,y = {:.6e}, N_cr,z = {:.6e}); \
             member is unstable — second-order amplification diverges",
            n_abs, n_cr, n_cr_y, n_cr_z,
        );
        return make("second_order_stability", f64::INFINITY, 1.0, detail);
    }

    let alpha = 1.0 / (1.0 - n / n_cr);
    let axial_term = n_abs / (s.area_net * f);
    let bend_y_term = alpha * input.forces.my.abs() / (input.gamma_x * s.wy * f);
    let bend_z_term = alpha * input.forces.mz.abs() / (input.gamma_z * s.wz * f);
    let interaction = axial_term + bend_y_term + bend_z_term;

    let detail = format!(
        "GB 50017-2017 8.2: N_cr = min(π²EI_y/L_0y², π²EI_z/L_0z²) = \
         min({:.6e}, {:.6e}) = {:.6e}, α = 1/(1−N/N_cr) = 1/(1−({:.6e})/{:.6e}) = {:.6}; \
         N/(A_n f) + α·M_y/(γ_x W_y f) + α·M_z/(γ_z W_z f) = \
         {axial_term:.6} + {bend_y_term:.6} + {bend_z_term:.6} = {interaction:.6}",
        n_cr_y, n_cr_z, n_cr, n, n_cr, alpha,
    );
    make("second_order_stability", interaction, 1.0, detail)
}
