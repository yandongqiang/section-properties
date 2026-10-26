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
//!
//! Only buckling **curve b** is implemented (see [`ALPHA_1`]). The clause
//! numbers are those of GB 50017-2017; the 2003 equivalents are given because
//! many design offices still quote them.
//!
//! The shear check is clause 6.1.3's **peak** web stress. It used to be the
//! average-web simplification `V / (A_w·f_v)`, which is not what 6.1.3 says and
//! has been removed — see [`shear`] for exactly how the two relate and which
//! one is conservative for which shape.
//!
//! # What these checks assume
//!
//! The section is compact (no local buckling), the member is doubly symmetric,
//! there is no lateral-torsional buckling check, and forces are already
//! factored design values. [`shear`] adds three of its own, all recorded on that
//! function: `f_v = 0.58 f` is an **approximation** of a tabulated value (see
//! [`shear_strength`]), the strong-axis form is applied to the *resultant* of
//! both shear components, and a web is **required** — a section without one
//! cannot be described to this crate.
//! See the crate-level "limit states NOT implemented" list before relying on a
//! report.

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
