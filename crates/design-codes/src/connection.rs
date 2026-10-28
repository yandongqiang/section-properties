//! Connection design checks — GB 50017-2017 clauses 11 (welds) and 12 (bolts).
//!
//! Unlike the member checks in [`crate::gb50017`], connection checks take their
//! own input types (weld geometry, bolt arrangement) and are called individually
//! — there is no `check_connection` aggregator, because a connection rarely
//! involves all four limit states at once.
//!
//! # Implemented checks
//!
//! | Function | Clause | Expression |
//! |---|---|---|
//! | [`check_fillet_weld`] | 11.2.2 | `√((σ_f/β_f)² + τ_f²) / f_w^f ≤ 1` |
//! | [`check_butt_weld`] | 11.2.1 | `√(σ² + 3τ²) / (1.1·f) ≤ 1` |
//! | [`check_friction_bolt`] | 12.2.1 | `N_v / (k·n_f·μ·P) ≤ 1` |
//! | [`check_bearing_bolt`] | 12.3 | `√((N_v/N_v^b)² + (N_t/N_t^b)²) ≤ 1` |
//!
//! All inputs are SI: forces in N, lengths in m, stresses in Pa.
//!
//! # Assumptions
//!
//! - **Fillet weld throat thickness** `h_e = 0.7·h_f` assumes a 45° equal-leg
//!   fillet. Unequal-leg fillets are not handled.
//! - **Butt weld** is full-penetration: the weld is checked at the base metal
//!   design strength. Partial-penetration welds (clause 11.2.3) are not
//!   implemented.
//! - **Friction-type bolt** is checked in pure shear only. The combined
//!   shear-tension interaction (clause 12.2.2) is not implemented.
//! - **Bearing-type bolt** uses the von Mises circular interaction for combined
//!   shear and tension (clause 12.3.3). Bearing resistance on the connected
//!   plate (clause 12.3.2) is not implemented — it depends on plate geometry
//!   and edge distances that are not part of the bolt input.

use crate::{CheckResult, SteelMaterial};

/// Positive fillet weld strength increase coefficient `β_f = 1.22`
/// (GB 50017-2017 clause 11.2.2).
///
/// When the load is perpendicular to the weld longitudinal axis, the strength
/// is higher than for a parallel load by this factor. The combined-stress
/// form divides `σ_f` by `β_f` before taking the resultant with `τ_f`.
pub const BETA_F: f64 = 1.22;

/// Coefficient `k = 1.0` for friction-type bolts at the design stage
/// (GB 50017-2017 clause 12.2.1).
pub const FRICTION_COEFFICIENT_K: f64 = 1.0;

/// Throat-to-leg ratio for a 45° equal-leg fillet weld.
pub const FILLET_THROAT_RATIO: f64 = 0.7;

// ── Fillet weld ─────────────────────────────────────────────────────────

/// Fillet weld geometry and forces, SI.
///
/// The weld leg is assumed equal-legged at 45°. The effective length should
/// already deduct `2·h_f` from each end (GB 50017-2017 clause 11.3.2) unless
/// the weld is loaded around its full perimeter.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FilletWeld {
    /// Leg size `h_f` [m].
    pub leg_size: f64,
    /// Effective length `l_w` [m] — already deducting `2·h_f` at each end.
    pub effective_length: f64,
    /// Normal force perpendicular to the weld longitudinal axis `N` [N].
    pub normal_force: f64,
    /// Shear force along the weld longitudinal axis `V` [N].
    pub shear_force: f64,
}

/// Design strength of a fillet weld: `f_w^f = 0.7 · f` [Pa].
///
/// GB 50017-2017 clause 11.2.2: the fillet weld design strength is `0.7` times
/// the design strength of the weaker base metal. Pass the weaker of the two
/// connected materials' design strengths as `f`.
#[must_use]
pub fn fillet_weld_strength(f: f64) -> f64 {
    FILLET_THROAT_RATIO * f
}

/// Check a fillet weld — GB 50017-2017 clause 11.2.2.
///
/// ```text
/// h_e = 0.7 · h_f               (throat thickness)
/// σ_f = N / (h_e · l_w)         (normal stress, perpendicular to weld)
/// τ_f = V / (h_e · l_w)         (shear stress, along weld)
/// f_w^f = 0.7 · f               (weld design strength)
/// √((σ_f/β_f)² + τ_f²) / f_w^f ≤ 1
/// ```
///
/// `β_f = 1.22` is the positive fillet weld strength increase coefficient.
/// When only shear is present (`N = 0`), the check reduces to `τ_f / f_w^f ≤ 1`.
/// When only normal force is present (`V = 0`), it reduces to
/// `σ_f / (β_f · f_w^f) ≤ 1`.
#[must_use]
pub fn check_fillet_weld(weld: &FilletWeld, material: &SteelMaterial) -> CheckResult {
    let h_e = FILLET_THROAT_RATIO * weld.leg_size;
    let area = h_e * weld.effective_length;
    let sigma_f = weld.normal_force.abs() / area;
    let tau_f = weld.shear_force.abs() / area;
    let fw = fillet_weld_strength(material.f);
    let demand = ((sigma_f / BETA_F).powi(2) + tau_f * tau_f).sqrt();
    let detail = format!(
        "GB 50017-2017 11.2.2: h_e = 0.7·h_f = {h_e:.6e} m, A = h_e·l_w = {area:.6e} m², \
         σ_f = N/A = {sigma_f:.6e} Pa, τ_f = V/A = {tau_f:.6e} Pa, \
         f_w^f = 0.7·f = {fw:.6e} Pa, β_f = {BETA_F}; \
         √((σ_f/β_f)² + τ_f²) = {demand:.6e} Pa; utilisation = {:.6}",
        demand / fw
    );
    CheckResult {
        name: "fillet_weld",
        utilization: demand / fw,
        capacity: fw,
        demand,
        governing: false,
        detail,
    }
}

// ── Butt weld ───────────────────────────────────────────────────────────

/// Full-penetration butt weld geometry and forces, SI.
///
/// The weld is checked at the base metal design strength. `thickness` is the
/// plate thickness (throat thickness for a full-penetration single-V or square
/// groove).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ButtWeld {
    /// Plate thickness `t` [m].
    pub thickness: f64,
    /// Effective length `l_w` [m].
    pub effective_length: f64,
    /// Axial force `N` [N] (tension or compression, used by magnitude).
    pub axial_force: f64,
    /// Shear force `V` [N].
    pub shear_force: f64,
    /// Bending moment `M` [N·m].
    pub moment: f64,
}

/// Check a full-penetration butt weld — GB 50017-2017 clause 11.2.1.
///
/// ```text
/// σ = N/(t·l_w) + 6·M/(t·l_w²)         (normal stress)
/// τ = V/(t·l_w)                        (shear stress)
/// √(σ² + 3·τ²) / (1.1·f) ≤ 1           (von Mises, 1.1 combined factor)
/// ```
///
/// The `1.1` factor on `f` is the combined-stress allowance of clause 11.2.1.
/// A full-penetration butt weld is checked at the base metal design strength;
/// partial-penetration welds (clause 11.2.3) are not implemented.
#[must_use]
pub fn check_butt_weld(weld: &ButtWeld, material: &SteelMaterial) -> CheckResult {
    let t = weld.thickness;
    let lw = weld.effective_length;
    let sigma = weld.axial_force.abs() / (t * lw) + 6.0 * weld.moment.abs() / (t * lw * lw);
    let tau = weld.shear_force.abs() / (t * lw);
    let demand = (sigma * sigma + 3.0 * tau * tau).sqrt();
    let capacity = 1.1 * material.f;
    let detail = format!(
        "GB 50017-2017 11.2.1: σ = N/(t·l_w) + 6M/(t·l_w²) = {sigma:.6e} Pa, \
         τ = V/(t·l_w) = {tau:.6e} Pa, √(σ² + 3τ²) = {demand:.6e} Pa; \
         1.1·f = {capacity:.6e} Pa; utilisation = {:.6}",
        demand / capacity
    );
    CheckResult {
        name: "butt_weld",
        utilization: demand / capacity,
        capacity,
        demand,
        governing: false,
        detail,
    }
}

// ── Bolt — friction type ────────────────────────────────────────────────

/// Friction-type high-strength bolt in shear, SI.
///
/// All forces are per-bolt values. For a bolt group, divide the total shear
/// by the number of bolts before calling [`check_friction_bolt`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrictionBolt {
    /// Number of friction surfaces `n_f` (1 for single shear, 2 for double).
    pub n_f: f64,
    /// Friction coefficient `μ` (0.30–0.50 depending on surface treatment).
    pub mu: f64,
    /// Bolt pretension `P` [N] (from GB 50017 Table 12.2.1 by bolt grade and
    /// diameter).
    pub pretension: f64,
    /// Applied shear force per bolt `N_v` [N].
    pub shear_force: f64,
}

/// Design shear capacity of a friction-type bolt: `N_v^b = k·n_f·μ·P` [N]
/// (GB 50017-2017 clause 12.2.1, `k = 1.0` at design stage).
#[must_use]
pub fn fricion_bolt_shear_capacity(n_f: f64, mu: f64, pretension: f64) -> f64 {
    FRICTION_COEFFICIENT_K * n_f * mu * pretension
}

/// Check a friction-type high-strength bolt in shear —
/// GB 50017-2017 clause 12.2.1.
///
/// ```text
/// N_v^b = k · n_f · μ · P       (design shear capacity, k = 1.0)
/// N_v / N_v^b ≤ 1
/// ```
///
/// This check is for **pure shear**. The combined shear-tension interaction
/// (clause 12.2.2, `N_v/(N_v^b·(1 - N_t/P)) ≤ 1`) is not implemented.
#[must_use]
pub fn check_friction_bolt(bolt: &FrictionBolt) -> CheckResult {
    let capacity = fricion_bolt_shear_capacity(bolt.n_f, bolt.mu, bolt.pretension);
    let demand = bolt.shear_force.abs();
    let detail = format!(
        "GB 50017-2017 12.2.1: N_v^b = k·n_f·μ·P = {FRICTION_COEFFICIENT_K}·{:.4}·{:.4}·{:.6e} = {capacity:.6e} N; \
         N_v = {demand:.6e} N; utilisation = {:.6}",
        bolt.n_f,
        bolt.mu,
        bolt.pretension,
        demand / capacity
    );
    CheckResult {
        name: "bolt_friction",
        utilization: demand / capacity,
        capacity,
        demand,
        governing: false,
        detail,
    }
}

// ── Bolt — bearing type ─────────────────────────────────────────────────

/// Bearing-type bolt in shear and tension, SI.
///
/// All forces are per-bolt values. The bolt shear capacity uses the shank
/// diameter; the tension capacity uses the tensile stress area (thread area).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BearingBolt {
    /// Number of shear planes `n_v` (1 for single shear, 2 for double).
    pub n_v: f64,
    /// Bolt shank diameter `d` [m].
    pub diameter: f64,
    /// Tensile stress area `A_e` [m²] (effective area at the threads).
    pub effective_area: f64,
    /// Applied shear force `N_v` [N].
    pub shear_force: f64,
    /// Applied tension force `N_t` [N].
    pub tension_force: f64,
    /// Bolt shear design strength `f_v^b` [Pa].
    pub shear_strength: f64,
    /// Bolt tension design strength `f_t^b` [Pa].
    pub tension_strength: f64,
}

/// Check a bearing-type bolt in shear and tension —
/// GB 50017-2017 clause 12.3.
///
/// ```text
/// N_v^b = n_v · (π·d²/4) · f_v^b     (shear capacity)
/// N_t^b = A_e · f_t^b               (tension capacity)
/// √((N_v/N_v^b)² + (N_t/N_t^b)²) ≤ 1
/// ```
///
/// The interaction is the circular (von Mises) form of clause 12.3.3. Bearing
/// resistance on the connected plate (clause 12.3.2) is not implemented — it
/// depends on plate thickness and edge distances.
#[must_use]
pub fn check_bearing_bolt(bolt: &BearingBolt) -> CheckResult {
    let pi = std::f64::consts::PI;
    let n_v_cap = bolt.n_v * (pi * bolt.diameter * bolt.diameter / 4.0) * bolt.shear_strength;
    let n_t_cap = bolt.effective_area * bolt.tension_strength;
    let v_util = bolt.shear_force.abs() / n_v_cap;
    let t_util = bolt.tension_force.abs() / n_t_cap;
    let demand = (v_util * v_util + t_util * t_util).sqrt();
    let detail = format!(
        "GB 50017-2017 12.3: N_v^b = n_v·(πd²/4)·f_v^b = {n_v_cap:.6e} N, \
         N_t^b = A_e·f_t^b = {n_t_cap:.6e} N; \
         N_v/N_v^b = {v_util:.6}, N_t/N_t^b = {t_util:.6}; \
         √((N_v/N_v^b)² + (N_t/N_t^b)²) = {demand:.6}"
    );
    CheckResult {
        name: "bolt_bearing",
        utilization: demand,
        capacity: 1.0,
        demand,
        governing: false,
        detail,
    }
}
