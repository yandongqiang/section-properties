//! # Timber member checks — EN 1995-1-1 / GB 50005
//!
//! Member design checks for structural timber (glulam / solid timber) expressed
//! as pure functions, following the same philosophy as [`crate::gb50017`]:
//! every input is a plain SI number, every output is a utilisation ratio.
//!
//! ## Implemented limit states
//!
//! | # | Check | Clause |
//! |---|---|---|
//! | 1 | Axial tension | EN 1995-1-1 §6.1.2 |
//! | 2 | Axial compression (crushing) | EN 1995-1-1 §6.1.4 |
//! | 3 | Flexural buckling about major axis | EN 1995-1-1 §6.3.2(1) |
//! | 4 | Flexural buckling about minor axis | EN 1995-1-1 §6.3.2(1) |
//! | 5 | Bending about major axis | EN 1995-1-1 §6.1.6 |
//! | 6 | Bending about minor axis | EN 1995-1-1 §6.1.6 |
//! | 7 | Shear (rectangular) | EN 1995-1-1 §6.1.7 |
//! | 8 | Combined compression + bending (major) | EN 1995-1-1 §6.3.2(3) |
//! | 9 | Combined compression + bending (minor) | EN 1995-1-1 §6.3.2(3) |
//!
//! ## Not implemented
//!
//! - Tension–bending interaction (§6.1.2 + §6.1.6) — rare for timber columns.
//! - Lateral-torsional buckling of beams (§6.3.3) — requires effective length
//!   and load-position factors not carried in [`TimberDesignInput`].
//! - Shear buckling of thin-webbed sections.
//! - Bearing / compression perpendicular to grain (§6.1.5).
//! - Combined shear and torsion.
//! - Serviceability (deflection / vibration) — requires span / loading data
//!   not available at the member-check level.
//!
//! ## Design values
//!
//! The characteristic strengths in [`TimberMaterial`] are modified by the
//! load-duration and moisture factor `k_mod` and divided by the partial factor
//! `γ_M`:
//!
//! ```text
//! f_d = k_mod · f_k / γ_M
//! ```
//!
//! `k_mod` and `γ_M` are passed in [`TimberDesignInput`] because they depend on
//! the load-duration class and service class, which are project-level decisions
//! the member check cannot infer.

use core::f64::consts::PI;

use crate::{CheckResult, DesignError, MemberDesignReport, MemberForces};

// ── Section ──────────────────────────────────────────────────────────────

/// Section properties needed by the timber checks, **strictly SI**.
///
/// Timber sections are typically rectangular; the checks use `A`, `W` and `I`
/// only — no web, flange or torsion data.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TimberSection {
    /// Gross area `A` \[m²\].
    pub area: f64,
    /// Section modulus about the major axis `W_y` \[m³\].
    pub wy: f64,
    /// Section modulus about the minor axis `W_z` \[m³\].
    pub wz: f64,
    /// Second moment of area about the major axis `I_y` \[m⁴\].
    pub iy: f64,
    /// Second moment of area about the minor axis `I_z` \[m⁴\].
    pub iz: f64,
}

impl TimberSection {
    /// Construct from SI values.
    pub fn new(area: f64, wy: f64, wz: f64, iy: f64, iz: f64) -> Self {
        Self {
            area,
            wy,
            wz,
            iy,
            iz,
        }
    }
}

// ── Material ─────────────────────────────────────────────────────────────

/// Characteristic timber strengths and moduli, SI (Pa).
///
/// For GL24h (EN 14080): `fm_k = 24 MPa`, `ft0_k = 16.5 MPa`,
/// `fc0_k = 24 MPa`, `fv_k = 2.7 MPa`, `E0_mean = 11.6 GPa`,
/// `E0_05 = 9.4 GPa`, `G_mean = 0.725 GPa`, `ρ_m = 420 kg/m³`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TimberMaterial {
    /// Characteristic bending strength `f_m,k` \[Pa\].
    pub fm_k: f64,
    /// Characteristic tensile strength along grain `f_t,0,k` \[Pa\].
    pub ft0_k: f64,
    /// Characteristic compressive strength along grain `f_c,0,k` \[Pa\].
    pub fc0_k: f64,
    /// Characteristic shear strength `f_v,k` \[Pa\].
    pub fv_k: f64,
    /// Mean modulus of elasticity along grain `E_0,mean` \[Pa\].
    pub e0_mean: f64,
    /// 5th-percentile modulus along grain `E_0,05` \[Pa\].
    pub e0_05: f64,
    /// Mean shear modulus `G_mean` \[Pa\].
    pub g_mean: f64,
    /// Mean density `ρ_m` \[kg/m³\].
    pub rho_m: f64,
}

impl TimberMaterial {
    /// Construct from SI values (Pa).
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        fm_k: f64,
        ft0_k: f64,
        fc0_k: f64,
        fv_k: f64,
        e0_mean: f64,
        e0_05: f64,
        g_mean: f64,
        rho_m: f64,
    ) -> Self {
        Self {
            fm_k,
            ft0_k,
            fc0_k,
            fv_k,
            e0_mean,
            e0_05,
            g_mean,
            rho_m,
        }
    }

    /// GL24h glulam properties (EN 14080).
    pub const fn gl24h() -> Self {
        Self {
            fm_k: 24.0e6,
            ft0_k: 16.5e6,
            fc0_k: 24.0e6,
            fv_k: 2.7e6,
            e0_mean: 11.6e9,
            e0_05: 9.4e9,
            g_mean: 0.725e9,
            rho_m: 420.0,
        }
    }
}

// ── Design input ─────────────────────────────────────────────────────────

/// All inputs for one timber member check.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimberDesignInput {
    /// Factored design forces.
    pub forces: MemberForces,
    /// Section properties, SI.
    pub section: TimberSection,
    /// Material, SI.
    pub material: TimberMaterial,
    /// Unbraced / member length \[m\].
    pub length: f64,
    /// Effective-length factors `[μ_y, μ_z]` such that `l_0 = μ · L`.
    pub effective_length_factor: [f64; 2],
    /// Load-duration and moisture modification factor `k_mod` (EN 1995 Table 3.1).
    ///
    /// Permanent: 0.6 (service class 1), 0.7 (class 2).
    /// Long-term: 0.7 / 0.8. Medium-term: 0.8 / 0.9. Short-term: 0.9 / 1.1.
    pub k_mod: f64,
    /// Partial factor for material `γ_M` (EN 1995 Table 2.1).
    ///
    /// Solid timber: 1.3. Glulam: 1.25. LVL: 1.2. Joints: 1.1–1.3.
    pub gamma_m: f64,
    /// Imperfection factor `β_c` for flexural buckling (EN 1995 §6.3.2(3)).
    ///
    /// Solid timber: 0.2. Glulam: 0.1. LVL: 0.1.
    pub beta_c: f64,
}

impl TimberDesignInput {
    /// Construct with typical defaults: `μ_y = μ_z = 1.0`,
    /// `k_mod = 0.6` (permanent, service class 1),
    /// `γ_M = 1.25` (glulam), `β_c = 0.1` (glulam).
    pub fn new(
        forces: MemberForces,
        section: TimberSection,
        material: TimberMaterial,
        length: f64,
    ) -> Self {
        Self {
            forces,
            section,
            material,
            length,
            effective_length_factor: [1.0, 1.0],
            k_mod: 0.6,
            gamma_m: 1.25,
            beta_c: 0.1,
        }
    }
}

impl Default for TimberDesignInput {
    fn default() -> Self {
        Self::new(
            MemberForces::default(),
            TimberSection::default(),
            TimberMaterial::default(),
            0.0,
        )
    }
}

// ── Design strengths ─────────────────────────────────────────────────────

/// Design strength `f_d = k_mod · f_k / γ_M`.
fn design_strength(f_k: f64, k_mod: f64, gamma_m: f64) -> f64 {
    k_mod * f_k / gamma_m
}

// ── Flexural buckling reduction factor (EN 1995-1-1 §6.3.2(1)) ───────────

/// Relative slenderness `λ_rel = (λ/π) · √(f_c,0,k / E_0,05)`.
///
/// `λ = l_0 / i` where `l_0 = μ · L` and `i = √(I/A)`.
fn relative_slenderness(
    length: f64,
    mu: f64,
    inertia: f64,
    area: f64,
    fc0_k: f64,
    e0_05: f64,
) -> f64 {
    let l0 = mu * length;
    let i = (inertia / area).sqrt();
    let lambda = l0 / i;
    lambda / PI * (fc0_k / e0_05).sqrt()
}

/// Instability factor `k_c` (EN 1995-1-1 §6.3.2(3)).
///
/// `k = 0.5·(1 + β_c·(λ_rel − 0.3) + λ_rel²)`
/// `k_c = 1 / (k + √(k² − λ_rel²))`
fn k_c(lambda_rel: f64, beta_c: f64) -> f64 {
    if lambda_rel < 0.3 {
        return 1.0;
    }
    let k = 0.5 * (1.0 + beta_c * (lambda_rel - 0.3) + lambda_rel * lambda_rel);
    let discriminant = k * k - lambda_rel * lambda_rel;
    if discriminant <= 0.0 {
        return 1.0;
    }
    1.0 / (k + discriminant.sqrt())
}

// ── Checks ───────────────────────────────────────────────────────────────

/// Run every implemented timber check for `input`.
pub fn check_timber_member(input: &TimberDesignInput) -> Result<MemberDesignReport, DesignError> {
    validate_timber(input)?;

    let f = &input.forces;
    let s = &input.section;
    let m = &input.material;
    let kmod = input.k_mod;
    let gm = input.gamma_m;

    let ft_d = design_strength(m.ft0_k, kmod, gm);
    let fc_d = design_strength(m.fc0_k, kmod, gm);
    let fm_d = design_strength(m.fm_k, kmod, gm);
    let fv_d = design_strength(m.fv_k, kmod, gm);

    let mut checks: Vec<CheckResult> = Vec::new();

    let n = f.n;
    let my = f.my.abs();
    let mz = f.mz.abs();
    let v = (f.vy * f.vy + f.vz * f.vz).sqrt();

    // 1. Axial tension
    if n > 0.0 {
        let demand = n;
        let capacity = s.area * ft_d;
        checks.push(CheckResult {
            name: "axial_tension",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.1.2: N / (A·f_t,d) = {:.3} / ({:.4e}·{:.3e}) = {:.3}",
                n,
                s.area,
                ft_d,
                n / capacity
            ),
        });
    }

    // 2. Axial compression (crushing)
    if n < 0.0 {
        let demand = -n;
        let capacity = s.area * fc_d;
        checks.push(CheckResult {
            name: "axial_compression",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.1.4: |N| / (A·f_c,d) = {:.3} / ({:.4e}·{:.3e}) = {:.3}",
                -n,
                s.area,
                fc_d,
                demand / capacity
            ),
        });
    }

    // 3–4. Flexural buckling
    let mut kc_y = 1.0;
    let mut kc_z = 1.0;
    if n < 0.0 {
        let lambda_rel_y = relative_slenderness(
            input.length,
            input.effective_length_factor[0],
            s.iy,
            s.area,
            m.fc0_k,
            m.e0_05,
        );
        kc_y = k_c(lambda_rel_y, input.beta_c);
        let demand = -n;
        let capacity = kc_y * s.area * fc_d;
        checks.push(CheckResult {
            name: "buckling_major",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.3.2(1): λ_rel,y = {:.3}, k_c,y = {:.4}, |N| / (k_c·A·f_c,d) = {:.3}",
                lambda_rel_y,
                kc_y,
                demand / capacity
            ),
        });

        let lambda_rel_z = relative_slenderness(
            input.length,
            input.effective_length_factor[1],
            s.iz,
            s.area,
            m.fc0_k,
            m.e0_05,
        );
        kc_z = k_c(lambda_rel_z, input.beta_c);
        let demand = -n;
        let capacity = kc_z * s.area * fc_d;
        checks.push(CheckResult {
            name: "buckling_minor",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.3.2(1): λ_rel,z = {:.3}, k_c,z = {:.4}, |N| / (k_c·A·f_c,d) = {:.3}",
                lambda_rel_z,
                kc_z,
                demand / capacity
            ),
        });
    }

    // 5. Bending major
    if my > 0.0 {
        let demand = my;
        let capacity = s.wy * fm_d;
        checks.push(CheckResult {
            name: "bending_major",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.1.6: M_y / (W_y·f_m,d) = {:.3} / ({:.4e}·{:.3e}) = {:.3}",
                my,
                s.wy,
                fm_d,
                demand / capacity
            ),
        });
    }

    // 6. Bending minor
    if mz > 0.0 {
        let demand = mz;
        let capacity = s.wz * fm_d;
        checks.push(CheckResult {
            name: "bending_minor",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.1.6: M_z / (W_z·f_m,d) = {:.3} / ({:.4e}·{:.3e}) = {:.3}",
                mz,
                s.wz,
                fm_d,
                demand / capacity
            ),
        });
    }

    // 7. Shear (rectangular: τ = 1.5·V/A)
    if v > 0.0 {
        let demand = 1.5 * v;
        let capacity = s.area * fv_d;
        checks.push(CheckResult {
            name: "shear",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "EN 1995 §6.1.7: 1.5·V / (A·f_v,d) = 1.5·{:.3} / ({:.4e}·{:.3e}) = {:.3}",
                v,
                s.area,
                fv_d,
                demand / capacity
            ),
        });
    }

    // 8–9. Combined compression + bending (§6.3.2(3))
    if n < 0.0 {
        let sigma_c = -n / s.area;
        let kc_y_fc_d = kc_y * fc_d;
        if my > 0.0 {
            let ratio_c = sigma_c / kc_y_fc_d;
            let ratio_m = my / (s.wy * fm_d);
            let util = ratio_c + ratio_m;
            checks.push(CheckResult {
                name: "combined_major",
                utilization: util,
                capacity: 1.0,
                demand: util,
                governing: false,
                detail: format!(
                    "EN 1995 §6.3.2(3): σ_c/(k_c·f_c,d) + M_y/(W_y·f_m,d) = {:.3} + {:.3} = {:.3}",
                    ratio_c, ratio_m, util
                ),
            });
        }
        if mz > 0.0 {
            let ratio_c = sigma_c / (kc_z * fc_d);
            let ratio_m = mz / (s.wz * fm_d);
            let util = ratio_c + ratio_m;
            checks.push(CheckResult {
                name: "combined_minor",
                utilization: util,
                capacity: 1.0,
                demand: util,
                governing: false,
                detail: format!(
                    "EN 1995 §6.3.2(3): σ_c/(k_c·f_c,d) + M_z/(W_z·f_m,d) = {:.3} + {:.3} = {:.3}",
                    ratio_c, ratio_m, util
                ),
            });
        }
    }

    // Mark the governing check.
    let max_util = checks.iter().map(|c| c.utilization).fold(0.0_f64, f64::max);
    let governing = if max_util > 0.0 {
        checks.iter().position(|c| c.utilization == max_util)
    } else {
        None
    };
    if let Some(idx) = governing {
        checks[idx].governing = true;
    }

    Ok(MemberDesignReport {
        checks,
        max_utilization: max_util,
        governing,
    })
}

// ── Validation ───────────────────────────────────────────────────────────

fn validate_timber(input: &TimberDesignInput) -> Result<(), DesignError> {
    use crate::{require_finite, require_positive};

    require_positive("section.area", input.section.area)?;
    require_positive("section.wy", input.section.wy)?;
    require_positive("section.wz", input.section.wz)?;
    require_positive("section.iy", input.section.iy)?;
    require_positive("section.iz", input.section.iz)?;

    require_positive("material.fm_k", input.material.fm_k)?;
    require_positive("material.ft0_k", input.material.ft0_k)?;
    require_positive("material.fc0_k", input.material.fc0_k)?;
    require_positive("material.fv_k", input.material.fv_k)?;
    require_positive("material.e0_mean", input.material.e0_mean)?;
    require_positive("material.e0_05", input.material.e0_05)?;
    require_positive("material.g_mean", input.material.g_mean)?;
    require_finite("material.rho_m", input.material.rho_m)?;

    require_positive("length", input.length)?;
    require_positive(
        "effective_length_factor[0]",
        input.effective_length_factor[0],
    )?;
    require_positive(
        "effective_length_factor[1]",
        input.effective_length_factor[1],
    )?;
    require_positive("k_mod", input.k_mod)?;
    require_positive("gamma_m", input.gamma_m)?;
    require_finite("beta_c", input.beta_c)?;

    require_finite("forces.n", input.forces.n)?;
    require_finite("forces.my", input.forces.my)?;
    require_finite("forces.mz", input.forces.mz)?;
    require_finite("forces.vy", input.forces.vy)?;
    require_finite("forces.vz", input.forces.vz)?;
    Ok(())
}

// ── Tests ────────────────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    fn rect_section(b: f64, h: f64) -> TimberSection {
        let area = b * h;
        let wy = b * h * h / 6.0;
        let wz = h * b * b / 6.0;
        let iy = b * h * h * h / 12.0;
        let iz = h * b * b * b / 12.0;
        TimberSection::new(area, wy, wz, iy, iz)
    }

    fn gl24h_input(forces: MemberForces, length: f64) -> TimberDesignInput {
        let mut input = TimberDesignInput::new(
            forces,
            rect_section(0.1, 0.2),
            TimberMaterial::gl24h(),
            length,
        );
        input.k_mod = 0.8;
        input
    }

    #[test]
    fn zero_forces_produce_zero_utilization() {
        let input = gl24h_input(MemberForces::default(), 3.0);
        let report = check_timber_member(&input).unwrap();
        assert_eq!(report.max_utilization, 0.0);
        assert!(report.governing.is_none());
    }

    #[test]
    fn pure_tension() {
        let input = gl24h_input(MemberForces::new(50e3, 0.0, 0.0, 0.0, 0.0), 3.0);
        let report = check_timber_member(&input).unwrap();
        let tension = report
            .checks
            .iter()
            .find(|c| c.name == "axial_tension")
            .unwrap();
        assert!(tension.utilization > 0.0);
        assert!(tension.governing);
    }

    #[test]
    fn pure_compression_includes_buckling() {
        let input = gl24h_input(MemberForces::new(-50e3, 0.0, 0.0, 0.0, 0.0), 3.0);
        let report = check_timber_member(&input).unwrap();
        assert!(report.checks.iter().any(|c| c.name == "axial_compression"));
        assert!(report.checks.iter().any(|c| c.name == "buckling_major"));
        assert!(report.checks.iter().any(|c| c.name == "buckling_minor"));
    }

    #[test]
    fn pure_bending() {
        let input = gl24h_input(MemberForces::new(0.0, 5e3, 0.0, 0.0, 0.0), 3.0);
        let report = check_timber_member(&input).unwrap();
        let bend = report
            .checks
            .iter()
            .find(|c| c.name == "bending_major")
            .unwrap();
        assert!(bend.utilization > 0.0);
        assert!(bend.governing);
    }

    #[test]
    fn pure_shear() {
        let input = gl24h_input(MemberForces::new(0.0, 0.0, 0.0, 10e3, 0.0), 3.0);
        let report = check_timber_member(&input).unwrap();
        let shear = report.checks.iter().find(|c| c.name == "shear").unwrap();
        assert!(shear.utilization > 0.0);
    }

    #[test]
    fn combined_compression_bending() {
        let input = gl24h_input(MemberForces::new(-30e3, 3e3, 0.0, 0.0, 0.0), 3.0);
        let report = check_timber_member(&input).unwrap();
        assert!(report.checks.iter().any(|c| c.name == "combined_major"));
        assert!(report.max_utilization > 0.0);
    }

    #[test]
    fn short_column_has_kc_near_one() {
        let input = gl24h_input(MemberForces::new(-10e3, 0.0, 0.0, 0.0, 0.0), 0.5);
        let report = check_timber_member(&input).unwrap();
        let buckling = report
            .checks
            .iter()
            .find(|c| c.name == "buckling_major")
            .unwrap();
        let kc = buckling.capacity / (0.1 * 0.2 * 0.8 * 24e6 / 1.25);
        assert!(
            kc > 0.95,
            "short column k_c should be near 1.0, got {kc:.4}"
        );
    }

    #[test]
    fn slender_column_has_kc_below_one() {
        let input = gl24h_input(MemberForces::new(-10e3, 0.0, 0.0, 0.0, 0.0), 6.0);
        let report = check_timber_member(&input).unwrap();
        let buckling = report
            .checks
            .iter()
            .find(|c| c.name == "buckling_major")
            .unwrap();
        let kc = buckling.capacity / (0.1 * 0.2 * 0.8 * 24e6 / 1.25);
        assert!(kc < 1.0, "slender column k_c should be < 1.0, got {kc:.4}");
    }

    #[test]
    fn gl24h_properties_match_en_14080() {
        let m = TimberMaterial::gl24h();
        assert_eq!(m.fm_k, 24.0e6);
        assert_eq!(m.ft0_k, 16.5e6);
        assert_eq!(m.fc0_k, 24.0e6);
        assert_eq!(m.fv_k, 2.7e6);
        assert_eq!(m.e0_mean, 11.6e9);
        assert_eq!(m.e0_05, 9.4e9);
        assert_eq!(m.g_mean, 0.725e9);
        assert_eq!(m.rho_m, 420.0);
    }

    #[test]
    fn invalid_input_rejected() {
        let input = TimberDesignInput::default();
        assert!(check_timber_member(&input).is_err());
    }
}
