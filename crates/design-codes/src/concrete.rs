//! # Reinforced-concrete member checks — GB 50010-2010
//!
//! Member design checks for rectangular RC sections, expressed as pure
//! functions following the same philosophy as [`crate::gb50017`] and
//! [`crate::timber`]: SI numbers in, utilisation ratios out.
//!
//! ## Reinforcement
//!
//! The model does not carry reinforcement layout data.  Checks use
//! **assumed reinforcement ratios** supplied in [`ConcreteDesignInput`]:
//!
//! * `rho_tension` — tension steel ratio `A_s / (b·d)`, default 1.0 %.
//! * `rho_shear` — shear reinforcement ratio `A_sv / (b·s)`, default 0.25 %.
//! * `fy_rebar` — rebar yield strength, default 335 MPa (HRB335).
//!
//! These are conservative starting points; the user can override them in the
//! design settings panel.
//!
//! ## Implemented limit states
//!
//! | # | Check | Clause |
//! |---|---|---|
//! | 1 | Flexural capacity (singly reinforced rectangular) | §6.2 |
//! | 2 | Shear capacity (concrete + stirrups) | §6.3 |
//! | 3 | Axial compression (short column) | §6.2.4 |
//! | 4 | Combined axial + flexure (linear interaction) | §6.2.4 |

use crate::{CheckResult, DesignError, MemberDesignReport, MemberForces};

// ── Section ──────────────────────────────────────────────────────────────

/// Rectangular RC section properties, SI.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ConcreteSection {
    /// Section width `b` \[m\].
    pub b: f64,
    /// Section height `h` \[m\].
    pub h: f64,
    /// Gross area `A = b·h` \[m²\].
    pub area: f64,
    /// Section modulus about major axis `W_y` \[m³\].
    pub wy: f64,
    /// Section modulus about minor axis `W_z` \[m³\].
    pub wz: f64,
    /// Second moment of area about major axis `I_y` \[m⁴\].
    pub iy: f64,
    /// Second moment of area about minor axis `I_z` \[m⁴\].
    pub iz: f64,
}

impl ConcreteSection {
    /// Construct a rectangular section from width and height (m).
    pub fn rectangle(b: f64, h: f64) -> Self {
        Self {
            b,
            h,
            area: b * h,
            wy: b * h * h / 6.0,
            wz: h * b * b / 6.0,
            iy: b * h * h * h / 12.0,
            iz: h * b * b * b / 12.0,
        }
    }
}

// ── Material ─────────────────────────────────────────────────────────────

/// Concrete material properties, SI (Pa).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ConcreteMaterial {
    /// Concrete cube compressive strength `f_cu` \[Pa\] (GB 50010 notation).
    pub fc: f64,
    /// Concrete tensile strength `f_t` \[Pa\].
    pub ft: f64,
    /// Rebar yield strength `f_y` \[Pa\].
    pub fy_rebar: f64,
}

impl ConcreteMaterial {
    /// Construct from SI values (Pa).
    pub fn new(fc: f64, ft: f64, fy_rebar: f64) -> Self {
        Self { fc, ft, fy_rebar }
    }

    /// C30 concrete (f_cu = 30 MPa, f_t = 1.43 MPa) with HRB335 rebar.
    pub const fn c30() -> Self {
        Self {
            fc: 30.0e6,
            ft: 1.43e6,
            fy_rebar: 335.0e6,
        }
    }
}

// ── Design input ─────────────────────────────────────────────────────────

/// All inputs for one RC member check.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConcreteDesignInput {
    /// Factored design forces.
    pub forces: MemberForces,
    /// Section properties, SI.
    pub section: ConcreteSection,
    /// Material, SI.
    pub material: ConcreteMaterial,
    /// Unbraced member length \[m\].
    pub length: f64,
    /// Tension reinforcement ratio `ρ = A_s / (b·d)`, default 0.01.
    pub rho_tension: f64,
    /// Shear reinforcement ratio `A_sv / (b·s)`, default 0.0025.
    pub rho_shear: f64,
    /// Concrete partial factor `γ_c`, default 1.4 (GB 50010).
    pub gamma_c: f64,
    /// Rebar partial factor `γ_s`, default 1.1 (GB 50010).
    pub gamma_s: f64,
}

impl ConcreteDesignInput {
    /// Construct with defaults: `ρ_t = 0.01`, `ρ_v = 0.0025`,
    /// `γ_c = 1.4`, `γ_s = 1.1`.
    pub fn new(
        forces: MemberForces,
        section: ConcreteSection,
        material: ConcreteMaterial,
        length: f64,
    ) -> Self {
        Self {
            forces,
            section,
            material,
            length,
            rho_tension: 0.01,
            rho_shear: 0.0025,
            gamma_c: 1.4,
            gamma_s: 1.1,
        }
    }
}

impl Default for ConcreteDesignInput {
    fn default() -> Self {
        Self::new(
            MemberForces::default(),
            ConcreteSection::default(),
            ConcreteMaterial::default(),
            0.0,
        )
    }
}

// ── GB 50010 stress-block factors ────────────────────────────────────────

/// Stress-block factor `α1` (GB 50010 §6.2.1).
///
/// `α1 = 1.0` for `f_cu ≤ 50 MPa`, decreasing linearly to 0.94 at C80.
fn alpha1(fc: f64) -> f64 {
    let fc_mpa = fc / 1.0e6;
    if fc_mpa <= 50.0 {
        1.0
    } else {
        (1.0 - 0.06 * (fc_mpa - 50.0) / 30.0).max(0.94)
    }
}

/// Stress-block factor `β1` (GB 50010 §6.2.1).
///
/// `β1 = 0.8` for `f_cu ≤ 50 MPa`, decreasing linearly to 0.74 at C80.
fn beta1(fc: f64) -> f64 {
    let fc_mpa = fc / 1.0e6;
    if fc_mpa <= 50.0 {
        0.8
    } else {
        (0.8 - 0.06 * (fc_mpa - 50.0) / 30.0).max(0.74)
    }
}

// ── Checks ───────────────────────────────────────────────────────────────

/// Run every implemented RC check for `input`.
pub fn check_concrete_member(
    input: &ConcreteDesignInput,
) -> Result<MemberDesignReport, DesignError> {
    validate_concrete(input)?;

    let f = &input.forces;
    let s = &input.section;
    let m = &input.material;
    let gc = input.gamma_c;
    let gs = input.gamma_s;

    let fc_d = m.fc / gc;
    let ft_d = m.ft / gc;
    let fy_d = m.fy_rebar / gs;

    let a1 = alpha1(m.fc);
    let b1 = beta1(m.fc);

    let d = 0.8 * s.h;
    let h0 = d;
    let as_tension = input.rho_tension * s.b * d;
    let av_over_s = input.rho_shear * s.b;

    let n = f.n;
    let my = f.my.abs();
    let mz = f.mz.abs();
    let v = (f.vy * f.vy + f.vz * f.vz).sqrt();

    let mut checks: Vec<CheckResult> = Vec::new();

    // 1. Flexural capacity (singly reinforced rectangular, major axis)
    if my > 0.0 {
        let x = fy_d * as_tension / (a1 * fc_d * s.b);
        let x_capped = x.min(b1 * h0);
        let mn = fy_d * as_tension * (h0 - x_capped / 2.0);
        let demand = my;
        let capacity = mn;
        checks.push(CheckResult {
            name: "flexure_major",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "GB 50010 §6.2: x = {:.4e} m, M_u = f_y·A_s·(h0−x/2) = {:.3} N·m, M/M_u = {:.3}",
                x_capped,
                mn,
                demand / capacity
            ),
        });
    }

    // 1b. Flexural capacity minor axis
    if mz > 0.0 {
        let d_minor = 0.8 * s.b;
        let as_minor = input.rho_tension * s.h * d_minor;
        let x = fy_d * as_minor / (a1 * fc_d * s.h);
        let x_capped = x.min(b1 * d_minor);
        let mn = fy_d * as_minor * (d_minor - x_capped / 2.0);
        let demand = mz;
        let capacity = mn;
        checks.push(CheckResult {
            name: "flexure_minor",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "GB 50010 §6.2 (minor): x = {:.4e} m, M_u = {:.3} N·m, M/M_u = {:.3}",
                x_capped,
                mn,
                demand / capacity
            ),
        });
    }

    // 2. Shear capacity (GB 50010 §6.3.4)
    if v > 0.0 {
        let vc = 0.7 * ft_d * s.b * h0;
        let vs = fy_d * av_over_s * h0;
        let vn = vc + vs;
        let demand = v;
        let capacity = vn;
        checks.push(CheckResult {
            name: "shear",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "GB 50010 §6.3.4: V_c = 0.7·f_t·b·h0 = {:.3}, V_s = f_yv·(A_sv/s)·h0 = {:.3}, V/V_n = {:.3}",
                vc, vs, demand / capacity
            ),
        });
    }

    // 3. Axial compression (short column, GB 50010 §6.2.4)
    if n < 0.0 {
        let ac = s.area - as_tension;
        let pn = 0.9 * (fc_d * ac + fy_d * as_tension);
        let demand = -n;
        let capacity = pn;
        checks.push(CheckResult {
            name: "axial_compression",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "GB 50010 §6.2.4: N_u = 0.9·(f_c·A_c + f_y·A_s) = {:.3} N, |N|/N_u = {:.3}",
                pn,
                demand / capacity
            ),
        });
    }

    // 3b. Axial tension
    if n > 0.0 {
        let nt = fy_d * as_tension;
        let demand = n;
        let capacity = nt;
        checks.push(CheckResult {
            name: "axial_tension",
            utilization: demand / capacity,
            capacity,
            demand,
            governing: false,
            detail: format!(
                "GB 50010: N_t = f_y·A_s = {:.3} N, N/N_t = {:.3}",
                nt,
                demand / capacity
            ),
        });
    }

    // 4. Combined axial + flexure (linear interaction)
    if n < 0.0 && my > 0.0 {
        let ac = s.area - as_tension;
        let pn = 0.9 * (fc_d * ac + fy_d * as_tension);
        let x = fy_d * as_tension / (a1 * fc_d * s.b);
        let x_capped = x.min(b1 * h0);
        let mn = fy_d * as_tension * (h0 - x_capped / 2.0);
        let ratio_n = (-n) / pn;
        let ratio_m = my / mn;
        let util = ratio_n + ratio_m;
        checks.push(CheckResult {
            name: "combined_axial_flexure",
            utilization: util,
            capacity: 1.0,
            demand: util,
            governing: false,
            detail: format!(
                "GB 50010 §6.2.4: |N|/N_u + M/M_u = {:.3} + {:.3} = {:.3}",
                ratio_n, ratio_m, util
            ),
        });
    }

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

fn validate_concrete(input: &ConcreteDesignInput) -> Result<(), DesignError> {
    use crate::{require_finite, require_positive};

    require_positive("section.b", input.section.b)?;
    require_positive("section.h", input.section.h)?;
    require_positive("section.area", input.section.area)?;

    require_positive("material.fc", input.material.fc)?;
    require_positive("material.ft", input.material.ft)?;
    require_positive("material.fy_rebar", input.material.fy_rebar)?;

    require_positive("length", input.length)?;
    require_positive("rho_tension", input.rho_tension)?;
    require_finite("rho_shear", input.rho_shear)?;
    if input.rho_shear < 0.0 {
        return Err(DesignError::NonPositive {
            field: "rho_shear",
            value: input.rho_shear,
        });
    }
    require_positive("gamma_c", input.gamma_c)?;
    require_positive("gamma_s", input.gamma_s)?;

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

    fn c30_input(forces: MemberForces, length: f64) -> ConcreteDesignInput {
        ConcreteDesignInput::new(
            forces,
            ConcreteSection::rectangle(0.3, 0.5),
            ConcreteMaterial::c30(),
            length,
        )
    }

    #[test]
    fn zero_forces_produce_zero_utilization() {
        let input = c30_input(MemberForces::default(), 3.0);
        let report = check_concrete_member(&input).unwrap();
        assert_eq!(report.max_utilization, 0.0);
        assert!(report.governing.is_none());
    }

    #[test]
    fn pure_flexure() {
        let input = c30_input(MemberForces::new(0.0, 100e3, 0.0, 0.0, 0.0), 3.0);
        let report = check_concrete_member(&input).unwrap();
        let flexure = report
            .checks
            .iter()
            .find(|c| c.name == "flexure_major")
            .unwrap();
        assert!(flexure.utilization > 0.0);
        assert!(flexure.governing);
    }

    #[test]
    fn pure_shear() {
        let input = c30_input(MemberForces::new(0.0, 0.0, 0.0, 50e3, 0.0), 3.0);
        let report = check_concrete_member(&input).unwrap();
        let shear = report.checks.iter().find(|c| c.name == "shear").unwrap();
        assert!(shear.utilization > 0.0);
    }

    #[test]
    fn pure_compression() {
        let input = c30_input(MemberForces::new(-500e3, 0.0, 0.0, 0.0, 0.0), 3.0);
        let report = check_concrete_member(&input).unwrap();
        let axial = report
            .checks
            .iter()
            .find(|c| c.name == "axial_compression")
            .unwrap();
        assert!(axial.utilization > 0.0);
    }

    #[test]
    fn combined_compression_flexure() {
        let input = c30_input(MemberForces::new(-300e3, 80e3, 0.0, 0.0, 0.0), 3.0);
        let report = check_concrete_member(&input).unwrap();
        assert!(
            report
                .checks
                .iter()
                .any(|c| c.name == "combined_axial_flexure")
        );
        assert!(report.max_utilization > 0.0);
    }

    #[test]
    fn c30_properties() {
        let m = ConcreteMaterial::c30();
        assert_eq!(m.fc, 30.0e6);
        assert_eq!(m.ft, 1.43e6);
        assert_eq!(m.fy_rebar, 335.0e6);
    }

    #[test]
    fn invalid_input_rejected() {
        let input = ConcreteDesignInput::default();
        assert!(check_concrete_member(&input).is_err());
    }

    #[test]
    fn higher_concrete_has_lower_beta1() {
        let c50 = beta1(50.0e6);
        let c80 = beta1(80.0e6);
        assert_eq!(c50, 0.8);
        assert!(c80 < 0.8);
        assert!(c80 >= 0.74);
    }
}
