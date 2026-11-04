//! AISC 360-22 *Specification for Structural Steel Buildings* — member
//! checks (Chapters D, E, F, G, H).
//!
//! Both LRFD (φ resistance factors) and ASD (Ω safety factors) methods are
//! implemented.  The limit-state expressions are identical; only the
//! resistance side differs.
//!
//! # Implemented limit states
//!
//! | Check | Chapter | Expression (LRFD) |
//! |-------|---------|-------------------|
//! | `axial_tension` | D2 | `P_r / (φ_t·F_y·A_g) ≤ 1` |
//! | `axial_compression` | E3 | `P_r / (φ_c·F_cr·A_g) ≤ 1` |
//! | `flexure_major` | F2 | `M_r / (φ_b·F_y·W_y) ≤ 1` |
//! | `flexure_minor` | F2 | `M_r / (φ_b·F_y·W_z) ≤ 1` |
//! | `shear` | G2 | `V_r / (φ_v·0.6·F_y·A_w) ≤ 1` |
//! | `combined_axial_bending` | H1-1 | interaction |
//!
//! # Resistance factors (LRFD)
//!
//! | φ | Value | Use |
//! |---|-------|-----|
//! | φ_t | 0.90 | Tension yielding (D2) |
//! | φ_c | 0.90 | Compression (E3) |
//! | φ_b | 0.90 | Flexure (F2) |
//! | φ_v | 1.00 | Shear (G2) |
//!
//! # Safety factors (ASD)
//!
//! | Ω | Value | Use |
//! |---|-------|-----|
//! | Ω_t | 1.67 | Tension yielding (D2) |
//! | Ω_c | 1.67 | Compression (E3) |
//! | Ω_b | 1.67 | Flexure (F2) |
//! | Ω_v | 1.50 | Shear (G2) |
//!
//! # Limitations
//!
//! * **F2** assumes the section is compact and laterally supported (no LTB).
//!   Lateral-torsional buckling (F3–F5) is not implemented.
//! * **E3** uses the effective length `KL/r` with `K` from
//!   [`DesignInput::effective_length_factor`].
//! * **D2** checks yielding on the gross area; rupture on the net area (D3)
//!   is not implemented (requires `F_u`).
//! * The plastic section modulus `Z` is not available in [`SteelSection`];
//!   flexure conservatively uses the elastic modulus `W` (M_y = F_y·W).
//!
//! # Units
//!
//! All inputs are SI (Pa, N, m, …) as provided by [`crate::DesignInput`].

use crate::{CheckResult, DesignInput, MemberDesignReport};

// ── LRFD resistance factors ──────────────────────────────────────────
const PHI_T: f64 = 0.90;
const PHI_C: f64 = 0.90;
const PHI_B: f64 = 0.90;
const PHI_V: f64 = 1.00;

// ── ASD safety factors ───────────────────────────────────────────────
const OMEGA_T: f64 = 1.67;
const OMEGA_C: f64 = 1.67;
const OMEGA_B: f64 = 1.67;
const OMEGA_V: f64 = 1.50;

/// Run all implemented AISC 360-22 LRFD checks for `input`.
pub(crate) fn check_lrfd(input: &DesignInput) -> MemberDesignReport {
    run_checks(input, Method::Lrfd)
}

/// Run all implemented AISC 360-22 ASD checks for `input`.
pub(crate) fn check_asd(input: &DesignInput) -> MemberDesignReport {
    run_checks(input, Method::Asd)
}

#[derive(Clone, Copy)]
enum Method {
    Lrfd,
    Asd,
}

impl Method {
    /// Tension resistance factor: φ_t (LRFD) or 1/Ω_t (ASD).
    fn tension(self) -> f64 {
        match self {
            Self::Lrfd => PHI_T,
            Self::Asd => 1.0 / OMEGA_T,
        }
    }
    fn compression(self) -> f64 {
        match self {
            Self::Lrfd => PHI_C,
            Self::Asd => 1.0 / OMEGA_C,
        }
    }
    fn bending(self) -> f64 {
        match self {
            Self::Lrfd => PHI_B,
            Self::Asd => 1.0 / OMEGA_B,
        }
    }
    fn shear(self) -> f64 {
        match self {
            Self::Lrfd => PHI_V,
            Self::Asd => 1.0 / OMEGA_V,
        }
    }
    fn label(self) -> &'static str {
        match self {
            Self::Lrfd => "LRFD",
            Self::Asd => "ASD",
        }
    }
}

fn run_checks(input: &DesignInput, method: Method) -> MemberDesignReport {
    let mut checks = vec![
        axial_tension(input, method),
        axial_compression(input, method),
        flexure_major(input, method),
        flexure_minor(input, method),
        shear(input, method),
        combined_axial_bending(input, method),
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
        utilization: if capacity.abs() > 0.0 {
            demand / capacity
        } else {
            0.0
        },
        capacity,
        demand,
        governing: false,
        detail,
    }
}

/// Critical stress F_cr (AISC E3):
///
/// ```text
/// F_e = π²E / (KL/r)²
/// if KL/r ≤ 4.71·√(E/F_y):  F_cr = 0.658^(F_y/F_e) · F_y
/// else:                      F_cr = 0.877 · F_e
/// ```
fn critical_stress(fy: f64, e: f64, kl_r: f64) -> f64 {
    let fe = std::f64::consts::PI.powi(2) * e / (kl_r * kl_r);
    let limit = 4.71 * (e / fy).sqrt();
    if kl_r <= limit {
        0.658_f64.powf(fy / fe) * fy
    } else {
        0.877 * fe
    }
}

/// Web shear area A_w = h_w · t_w.
fn shear_area(input: &DesignInput) -> f64 {
    input.section.hw * input.section.tw
}

/// Axial tension — AISC D2-1.
fn axial_tension(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let ag = input.section.area;
    let demand = input.forces.n.max(0.0);
    let capacity = method.tension() * fy * ag;
    let detail = if input.forces.n <= 0.0 {
        format!(
            "AISC D2 ({}): P_r = {:.6e} N is compressive; tension check inactive",
            method.label(),
            input.forces.n
        )
    } else {
        format!(
            "AISC D2 ({}): P_r = {:.6e} N; φ·F_y·A_g = {:.3}·{:.6e}·{:.6e} = {:.6e} N",
            method.label(),
            demand,
            method.tension(),
            fy,
            ag,
            capacity,
        )
    };
    make("axial_tension", demand, capacity, detail)
}

/// Axial compression — AISC E3.
fn axial_compression(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let e = input.material.e;
    let ag = input.section.area;
    let demand = (-input.forces.n).max(0.0);

    if demand == 0.0 {
        return make(
            "axial_compression",
            0.0,
            1.0,
            format!(
                "AISC E3 ({}): P_r = 0; no compression, check inactive",
                method.label()
            ),
        );
    }

    let iy = input.section.iy;
    let iz = input.section.iz;
    let ry = (iy / ag).sqrt();
    let rz = (iz / ag).sqrt();
    let ky = input.effective_length_factor[0] * input.length;
    let kz = input.effective_length_factor[1] * input.length;
    let kl_ry = ky / ry;
    let kl_rz = kz / rz;
    let kl_r = kl_ry.max(kl_rz);

    let fcr = critical_stress(fy, e, kl_r);
    let capacity = method.compression() * fcr * ag;
    let detail = format!(
        "AISC E3 ({}): P_r = {:.6e} N; KL/r = {:.2} (max of y={:.2}, z={:.2}); \
         F_cr = {:.6e} Pa; φ·F_cr·A_g = {:.6e} N",
        method.label(),
        demand,
        kl_r,
        kl_ry,
        kl_rz,
        fcr,
        capacity,
    );
    make("axial_compression", demand, capacity, detail)
}

/// Flexure about major axis — AISC F2 (compact, laterally supported).
fn flexure_major(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let wy = input.section.wy;
    let demand = input.forces.my.abs();
    let mn = fy * wy;
    let capacity = method.bending() * mn;
    let detail = format!(
        "AISC F2 ({}): M_r = {:.6e} N·m; M_n = F_y·W_y = {:.6e}·{:.6e} = {:.6e} N·m; \
         φ·M_n = {:.6e} N·m",
        method.label(),
        demand,
        fy,
        wy,
        mn,
        capacity,
    );
    make("flexure_major", demand, capacity, detail)
}

/// Flexure about minor axis — AISC F2.
fn flexure_minor(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let wz = input.section.wz;
    let demand = input.forces.mz.abs();
    let mn = fy * wz;
    let capacity = method.bending() * mn;
    let detail = format!(
        "AISC F2 ({}): M_r = {:.6e} N·m; M_n = F_y·W_z = {:.6e}·{:.6e} = {:.6e} N·m; \
         φ·M_n = {:.6e} N·m",
        method.label(),
        demand,
        fy,
        wz,
        mn,
        capacity,
    );
    make("flexure_minor", demand, capacity, detail)
}

/// Shear — AISC G2.
fn shear(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let aw = shear_area(input);
    let demand = input.forces.vy.abs().max(input.forces.vz.abs());
    let vn = 0.6 * fy * aw;
    let capacity = method.shear() * vn;
    let detail = format!(
        "AISC G2 ({}): V_r = {:.6e} N; A_w = h_w·t_w = {:.6e}·{:.6e} = {:.6e} m²; \
         V_n = 0.6·F_y·A_w = {:.6e} N; φ·V_n = {:.6e} N",
        method.label(),
        demand,
        input.section.hw,
        input.section.tw,
        aw,
        vn,
        capacity,
    );
    make("shear", demand, capacity, detail)
}

/// Combined axial and bending — AISC H1-1.
fn combined_axial_bending(input: &DesignInput, method: Method) -> CheckResult {
    let fy = input.material.fy;
    let e = input.material.e;
    let ag = input.section.area;
    let wy = input.section.wy;
    let wz = input.section.wz;

    let pr = input.forces.n.abs();
    let mr_y = input.forces.my.abs();
    let mr_z = input.forces.mz.abs();

    // Compression capacity (same as E3).
    let iy = input.section.iy;
    let iz = input.section.iz;
    let ry = (iy / ag).sqrt();
    let rz = (iz / ag).sqrt();
    let ky = input.effective_length_factor[0] * input.length;
    let kz = input.effective_length_factor[1] * input.length;
    let kl_r = (ky / ry).max(kz / rz);
    let fcr = critical_stress(fy, e, kl_r);
    let pc = method.compression() * fcr * ag;

    // Bending capacities (same as F2).
    let mc_y = method.bending() * fy * wy;
    let mc_z = method.bending() * fy * wz;

    if pc <= 0.0 || mc_y <= 0.0 || mc_z <= 0.0 {
        return make(
            "combined_axial_bending",
            0.0,
            1.0,
            format!(
                "AISC H1-1 ({}): zero capacity (P_c={:.6e}, M_cy={:.6e}, M_cz={:.6e}); skipped",
                method.label(),
                pc,
                mc_y,
                mc_z,
            ),
        );
    }

    let pr_pc = pr / pc;
    let m_y_ratio = mr_y / mc_y;
    let m_z_ratio = mr_z / mc_z;

    let (interaction, detail) = if pr_pc >= 0.2 {
        let val = pr_pc + 8.0 / 9.0 * (m_y_ratio + m_z_ratio);
        (
            val,
            format!(
                "AISC H1-1 ({}): P_r/P_c = {:.4} ≥ 0.2 → P_r/P_c + 8/9·(M_ry/M_cy + M_rz/M_cz) \
                 = {:.4} + 8/9·({:.4} + {:.4}) = {:.4}",
                method.label(),
                pr_pc,
                pr_pc,
                m_y_ratio,
                m_z_ratio,
                val,
            ),
        )
    } else {
        let val = pr_pc / 2.0 + m_y_ratio + m_z_ratio;
        (
            val,
            format!(
                "AISC H1-1 ({}): P_r/P_c = {:.4} < 0.2 → P_r/(2·P_c) + M_ry/M_cy + M_rz/M_cz \
                 = {:.4} + {:.4} + {:.4} = {:.4}",
                method.label(),
                pr_pc,
                pr_pc / 2.0,
                m_y_ratio,
                m_z_ratio,
                val,
            ),
        )
    };

    make("combined_axial_bending", interaction, 1.0, detail)
}
