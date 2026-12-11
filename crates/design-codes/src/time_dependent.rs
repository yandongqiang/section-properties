//! Time-dependent concrete behaviour: creep, shrinkage, strength/modulus
//! development and step-by-step creep algorithms.
//!
//! Pure functions only — no model, no GUI.  Intended to be consumed by a
//! construction-stage solver.
//!
//! # Models
//!
//! - [`Jtg3362CreepShrinkage`] — JTG 3362-2018 Appendix C (CEB-FIP 1990
//!   basis).  Two evaluation methods ([`JtgMethod`]):
//!   - `StagedTable` (default) — the bridge-design procedure of C.1.3 / C.2.3:
//!     notional values `εcs0` / `φ0` from Tables C.1.2 / C.2.2 (C40 basis,
//!     linear interpolation), RH taken as 55 % / 80 %, C50+ reduction
//!     `√(32.4/fck)`.
//!   - `Formula` — Eq. (C.1.1-1…5) and (C.2.1-1…7) with
//!     `fcm = 0.8·fcu,k + 8 MPa` and the actual RH.
//! - [`CebFip1990CreepShrinkage`] — CEB-FIP Model Code 1990 §2.1.6.4, with
//!   cement class (SL/N/R/RS) and constant-temperature maturity.
//!
//! Every numerical constant lives in a parameter struct whose `Default` is
//! the code value, so a GUI can expose all of them.  Each struct offers a
//! `provenance()` table ([`ParamInfo`]) with verification status and source.
//!
//! # Conventions
//!
//! - Time in **days** (concrete age), stresses / moduli in **MPa**, notional
//!   size `h = 2A/u` in **mm**.
//! - Shrinkage strain is returned as a **positive magnitude of shortening**
//!   (JTG convention; MC90 writes it negative).
//! - The creep coefficient is referred to the **28-day modulus** `Ec28`
//!   (JTG / MC90 convention), so the compliance is
//!   `J(t,t0) = 1/Ec(t0) + φ(t,t0)/Ec28` ([`compliance`]).
//!
//! # Step-by-step creep
//!
//! Both models are of *product* type, `φ(t,t0) = φ0(t0)·βc(t−t0)`, so a
//! single Dirichlet (Prony) series fit of `βc` ([`DirichletSeries`]) gives an
//! exact-in-form exponential algorithm ([`ExponentialCreepState`]) with the
//! ageing entering through the amplitude `φ0(t_i)` of each stress increment.
//! [`superposition_creep_strain`] is the direct (reference) integral.

#![allow(clippy::too_many_arguments)]

/// Verification status of a code-derived parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VerificationStatus {
    /// Checked against the primary code text.
    Verified,
    /// Checked against a reliable secondary source (benchmark, reprint,
    /// software documentation quoting the code).
    VerifiedSecondary,
    /// Partly verified, or an interpretation of the code text.
    Partial,
    /// Not verified.
    Unverified,
}

/// Provenance record of one editable parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParamInfo {
    /// Field name in the parameter struct.
    pub key: &'static str,
    /// Short description (Chinese / symbol).
    pub label: &'static str,
    /// Unit string ("" = dimensionless).
    pub unit: &'static str,
    /// Code default value.
    pub default: f64,
    /// Verification status.
    pub status: VerificationStatus,
    /// Source (code, clause, table / URL).
    pub source: &'static str,
}

const SRC_JTG_C11: &str = "JTG 3362-2018 Appendix C, C.1.1 Eq.(C.1.1-1..5) (MoT English edition JTG 3362-2018(EN), xxgk.mot.gov.cn P020250113407723394396.pdf)";
const SRC_JTG_C21: &str =
    "JTG 3362-2018 Appendix C, C.2.1 Eq.(C.2.1-1..7) (MoT English edition JTG 3362-2018(EN))";
const SRC_JTG_C12: &str = "JTG 3362-2018 Table C.1.2 + notes";
const SRC_JTG_C22: &str = "JTG 3362-2018 Table C.2.2 + notes 3/4, C.2.3 note (t0>90 d)";
const SRC_JTG_C23: &str = "JTG 3362-2018 C.1.3 / C.2.3 (RH=55%/80% buckets)";
const SRC_JTG_C24: &str = "JTG 3362-2018 C.2.4 Table C.2.4 (fly ash)";
const SRC_JTG_BG: &str =
    "JTG 3362-2018 Background to Provisions, Appendix C (C-1..C-7, C40 basis of tables)";
const SRC_MC90_SOF: &str = "CEB-FIP MC1990 §2.1.6.4 Eq.2.1-64..79, 2.1-87 (SOFiSTiK verification DCE-MC2, sofistik.de dce-mc2.pdf)";
const SRC_MC90_PGS: &str = "CEB-FIP MC1990 Eq.2.1-53/2.1-74 cement tables (WSDOT PGSuper Time-Dependent Material Models doc)";
const SRC_MC90_MEM: &str = "CEB-FIP MC1990 (from memory, not re-checked)";

// ---------------------------------------------------------------------------
// Shared CEB-FIP-1990-family coefficients
// ---------------------------------------------------------------------------

/// Coefficients shared by JTG 3362 Appendix C and CEB-FIP MC1990.
///
/// All defaults are identical in both codes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CreepShrinkageCoefficients {
    /// RH0 (%).
    pub rh0: f64,
    /// h0 (mm).
    pub h0: f64,
    /// t1 (d).
    pub t1: f64,
    /// fcm0 (MPa).
    pub fcm0: f64,
    /// 0.46 in φRH = 1 + (1−RH/RH0)/(0.46·(h/h0)^(1/3)).
    pub phi_rh_a: f64,
    /// Exponent 1/3 of (h/h0) in φRH.
    pub phi_rh_n: f64,
    /// 5.3 in β(fcm) = 5.3/(fcm/fcm0)^0.5.
    pub beta_fcm_a: f64,
    /// Exponent 0.5 in β(fcm).
    pub beta_fcm_n: f64,
    /// 0.1 in β(t0) = 1/(0.1 + (t0/t1)^0.2).
    pub beta_t0_a: f64,
    /// Exponent 0.2 in β(t0).
    pub beta_t0_n: f64,
    /// Exponent 0.3 in βc.
    pub beta_c_n: f64,
    /// 150 in βH.
    pub beta_h_a: f64,
    /// 1.2 in βH.
    pub beta_h_b: f64,
    /// Exponent 18 in βH.
    pub beta_h_n: f64,
    /// 250 in βH.
    pub beta_h_c: f64,
    /// Upper bound 1500 of βH.
    pub beta_h_max: f64,
    /// 160 in εs(fcm) = [160 + 10·βsc·(9 − fcm/fcm0)]·1e-6.
    pub eps_s_a: f64,
    /// 10 in εs(fcm).
    pub eps_s_b: f64,
    /// 9 in εs(fcm).
    pub eps_s_c: f64,
    /// Scale 1e-6 of εs(fcm).
    pub eps_s_scale: f64,
    /// 1.55 in βRH = 1.55·[1 − (RH/RH0)^3].
    pub beta_rh_a: f64,
    /// Exponent 3 in βRH.
    pub beta_rh_n: f64,
    /// 350 in βs.
    pub beta_s_a: f64,
    /// Exponent 2 of (h/h0) in βs.
    pub beta_s_hn: f64,
    /// Exponent 0.5 of βs.
    pub beta_s_n: f64,
}

impl Default for CreepShrinkageCoefficients {
    fn default() -> Self {
        Self {
            rh0: 100.0,
            h0: 100.0,
            t1: 1.0,
            fcm0: 10.0,
            phi_rh_a: 0.46,
            phi_rh_n: 1.0 / 3.0,
            beta_fcm_a: 5.3,
            beta_fcm_n: 0.5,
            beta_t0_a: 0.1,
            beta_t0_n: 0.2,
            beta_c_n: 0.3,
            beta_h_a: 150.0,
            beta_h_b: 1.2,
            beta_h_n: 18.0,
            beta_h_c: 250.0,
            beta_h_max: 1500.0,
            eps_s_a: 160.0,
            eps_s_b: 10.0,
            eps_s_c: 9.0,
            eps_s_scale: 1e-6,
            beta_rh_a: 1.55,
            beta_rh_n: 3.0,
            beta_s_a: 350.0,
            beta_s_hn: 2.0,
            beta_s_n: 0.5,
        }
    }
}

impl CreepShrinkageCoefficients {
    /// Provenance of every coefficient (verified in JTG 3362 primary text and
    /// cross-checked with the SOFiSTiK MC90 benchmark).
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Self::default();
        let v = VerificationStatus::Verified;
        let p = |key, label, unit, default, source| ParamInfo {
            key,
            label,
            unit,
            default,
            status: v,
            source,
        };
        vec![
            p("rh0", "RH0", "%", d.rh0, SRC_JTG_C11),
            p("h0", "h0", "mm", d.h0, SRC_JTG_C11),
            p("t1", "t1", "d", d.t1, SRC_JTG_C11),
            p("fcm0", "fcm0", "MPa", d.fcm0, SRC_JTG_C11),
            p("phi_rh_a", "φRH 0.46", "", d.phi_rh_a, SRC_JTG_C21),
            p("phi_rh_n", "φRH 指数 1/3", "", d.phi_rh_n, SRC_JTG_C21),
            p("beta_fcm_a", "β(fcm) 5.3", "", d.beta_fcm_a, SRC_JTG_C21),
            p(
                "beta_fcm_n",
                "β(fcm) 指数 0.5",
                "",
                d.beta_fcm_n,
                SRC_JTG_C21,
            ),
            p("beta_t0_a", "β(t0) 0.1", "", d.beta_t0_a, SRC_JTG_C21),
            p("beta_t0_n", "β(t0) 指数 0.2", "", d.beta_t0_n, SRC_JTG_C21),
            p("beta_c_n", "βc 指数 0.3", "", d.beta_c_n, SRC_JTG_C21),
            p("beta_h_a", "βH 150", "", d.beta_h_a, SRC_JTG_C21),
            p("beta_h_b", "βH 1.2", "", d.beta_h_b, SRC_JTG_C21),
            p("beta_h_n", "βH 指数 18", "", d.beta_h_n, SRC_JTG_C21),
            p("beta_h_c", "βH 250", "", d.beta_h_c, SRC_JTG_C21),
            p("beta_h_max", "βH 上限 1500", "", d.beta_h_max, SRC_JTG_C21),
            p("eps_s_a", "εs(fcm) 160", "", d.eps_s_a, SRC_JTG_C11),
            p("eps_s_b", "εs(fcm) 10", "", d.eps_s_b, SRC_JTG_C11),
            p("eps_s_c", "εs(fcm) 9", "", d.eps_s_c, SRC_JTG_C11),
            p(
                "eps_s_scale",
                "εs(fcm) ×1e-6",
                "",
                d.eps_s_scale,
                SRC_JTG_C11,
            ),
            p("beta_rh_a", "βRH 1.55", "", d.beta_rh_a, SRC_JTG_C11),
            p("beta_rh_n", "βRH 指数 3", "", d.beta_rh_n, SRC_JTG_C11),
            p("beta_s_a", "βs 350", "", d.beta_s_a, SRC_JTG_C11),
            p(
                "beta_s_hn",
                "βs (h/h0) 指数 2",
                "",
                d.beta_s_hn,
                SRC_JTG_C11,
            ),
            p("beta_s_n", "βs 指数 0.5", "", d.beta_s_n, SRC_JTG_C11),
        ]
    }

    /// φRH (Eq. C.2.1-3 / MC90 2.1-66).
    pub fn phi_rh(&self, rh: f64, h_mm: f64) -> f64 {
        1.0 + (1.0 - rh / self.rh0) / (self.phi_rh_a * (h_mm / self.h0).powf(self.phi_rh_n))
    }

    /// β(fcm) (Eq. C.2.1-4).
    pub fn beta_fcm(&self, fcm: f64) -> f64 {
        self.beta_fcm_a / (fcm / self.fcm0).powf(self.beta_fcm_n)
    }

    /// β(t0) (Eq. C.2.1-5).
    pub fn beta_t0(&self, t0: f64) -> f64 {
        1.0 / (self.beta_t0_a + (t0 / self.t1).powf(self.beta_t0_n))
    }

    /// βH (Eq. C.2.1-7), capped at `beta_h_max`.
    pub fn beta_h(&self, rh: f64, h_mm: f64) -> f64 {
        let v = self.beta_h_a
            * (1.0 + (self.beta_h_b * rh / self.rh0).powf(self.beta_h_n))
            * (h_mm / self.h0)
            + self.beta_h_c;
        v.min(self.beta_h_max)
    }

    /// βc(t−t0) (Eq. C.2.1-6) for a given βH.  Zero for `dt <= 0`.
    pub fn beta_c(&self, dt: f64, beta_h: f64) -> f64 {
        if dt <= 0.0 {
            return 0.0;
        }
        let x = dt / self.t1;
        (x / (beta_h + x)).powf(self.beta_c_n)
    }

    /// εs(fcm) (Eq. C.1.1-3).
    pub fn eps_s(&self, fcm: f64, beta_sc: f64) -> f64 {
        (self.eps_s_a + self.eps_s_b * beta_sc * (self.eps_s_c - fcm / self.fcm0))
            * self.eps_s_scale
    }

    /// βRH (Eq. C.1.1-4), positive magnitude.
    pub fn beta_rh(&self, rh: f64) -> f64 {
        self.beta_rh_a * (1.0 - (rh / self.rh0).powf(self.beta_rh_n))
    }

    /// βs(t−ts) (Eq. C.1.1-5) with an optional replacement `a_st` of the
    /// product `350·(h/h0)²` (temperature correction).  Zero for `dt <= 0`.
    pub fn beta_s_with(&self, dt: f64, a_st: f64) -> f64 {
        if dt <= 0.0 {
            return 0.0;
        }
        let x = dt / self.t1;
        (x / (a_st + x)).powf(self.beta_s_n)
    }

    /// `350·(h/h0)²`.
    pub fn beta_s_denominator(&self, h_mm: f64) -> f64 {
        self.beta_s_a * (h_mm / self.h0).powf(self.beta_s_hn)
    }

    /// βs(t−ts) (Eq. C.1.1-5).
    pub fn beta_s(&self, dt: f64, h_mm: f64) -> f64 {
        self.beta_s_with(dt, self.beta_s_denominator(h_mm))
    }
}

/// Product-type creep model `φ(t,t0) = φ0(t0)·βc(t−t0)`.
pub trait ProductCreepModel {
    /// Notional creep coefficient φ0 for loading age `t0` (all ageing and
    /// strength / fly-ash / high-strength factors included).
    fn phi0(&self, t0: f64) -> f64;
    /// Development function βc(t − t0) (non-ageing part, 0 at 0, → 1).
    fn beta_c(&self, dt: f64) -> f64;
    /// Creep coefficient φ(t,t0) (referred to Ec28).
    fn creep_coefficient(&self, t: f64, t0: f64) -> f64 {
        if t <= t0 {
            0.0
        } else {
            self.phi0(t0) * self.beta_c(t - t0)
        }
    }
}

/// Generic creep function (also implemented for closures `Fn(t, t0) -> φ`).
pub trait CreepFunction {
    /// φ(t, t0).
    fn phi(&self, t: f64, t0: f64) -> f64;
}

impl<F: Fn(f64, f64) -> f64> CreepFunction for F {
    fn phi(&self, t: f64, t0: f64) -> f64 {
        self(t, t0)
    }
}

// ---------------------------------------------------------------------------
// JTG 3362-2018 Appendix C
// ---------------------------------------------------------------------------

/// Evaluation method of JTG 3362 Appendix C.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JtgMethod {
    /// C.1.3 / C.2.3 bridge-design procedure: notional values from
    /// Tables C.1.2 / C.2.2 (linear interpolation), RH bucketed to 55 % /
    /// 80 % for βH, C50+ reduction √(32.4/fck).
    #[default]
    StagedTable,
    /// Eq. (C.1.1) / (C.2.1) directly with fcm = 0.8·fcu,k + 8 and the
    /// actual RH.  fcu,k is capped at the C50 threshold (the code defines
    /// fcm for C25–C50 only) and the √(32.4/fck) factor is applied above it.
    Formula,
}

/// JTG 3362-2018 Appendix C creep & shrinkage parameters.
///
/// All numeric fields are editable; `Default` = code values for a C50
/// member, RH = 80 %, h = 200 mm, ts = 3 d.
#[derive(Debug, Clone, PartialEq)]
pub struct Jtg3362CreepShrinkage {
    /// Shared CEB-FIP-family coefficients.
    pub coeffs: CreepShrinkageCoefficients,
    /// Evaluation method.
    pub method: JtgMethod,
    /// Cube characteristic strength fcu,k (MPa) — the grade, e.g. 50 for C50.
    pub fcu_k: f64,
    /// Axial characteristic strength fck (MPa) — Table 3.1.3, used by the
    /// C50+ reduction.  C50 = 32.4.
    pub fck: f64,
    /// Annual mean relative humidity RH (%).
    pub rh: f64,
    /// Notional size h = 2A/u (mm).
    pub h_mm: f64,
    /// Age at start of shrinkage ts (d); code: 3–7 d.
    pub ts: f64,
    /// Fly-ash mass content α (%), 0 = none (C.2.4).
    pub fly_ash_percent: f64,
    /// Optional mean temperature T (°C) for the Background correction
    /// (C-1..C-7); `None` = no correction (10–20 °C).
    pub temperature_c: Option<f64>,
    /// 0.8 in fcm = 0.8·fcu,k + 8.
    pub fcm_a: f64,
    /// 8 MPa in fcm = 0.8·fcu,k + 8.
    pub fcm_b: f64,
    /// βsc (5.0 for ordinary Portland / rapid-hardening cement).
    pub beta_sc: f64,
    /// Lower RH limit of validity (40 %).
    pub rh_min: f64,
    /// Upper RH limit of validity (99 %).
    pub rh_max: f64,
    /// RH bucket split (70 %).
    pub rh_split: f64,
    /// Representative RH for 40 ≤ RH < 70 (55 %).
    pub rh_rep_low: f64,
    /// Representative RH for 70 ≤ RH < 99 (80 %).
    pub rh_rep_high: f64,
    /// C50+ threshold on fcu,k (50 MPa).
    pub hs_fcu_threshold: f64,
    /// Reference fck in √(ref/fck) (32.4 MPa = fck of C50).
    pub hs_ref_fck: f64,
    /// Apply the C50+ reduction.
    pub hs_correction: bool,
    /// Exponent 0.5 of the C50+ reduction.
    pub hs_exponent: f64,
    /// Table C.1.2 εcs0 (×1e-3) for [low RH bucket, high RH bucket].
    pub eps_cs0_table: [f64; 2],
    /// Table C.2.2 h axis (mm).
    pub phi0_h_axis: [f64; 4],
    /// Table C.2.2 t0 axis (d).
    pub phi0_t0_axis: [f64; 6],
    /// Table C.2.2 φ0: `[t0 row][bucket*4 + h col]`.
    pub phi0_table: [[f64; 8]; 6],
    /// Table C.2.4 fly-ash content axis (%).
    pub fly_ash_axis: [f64; 3],
    /// Table C.2.4 t0 axis (d).
    pub fly_ash_t0_axis: [f64; 5],
    /// Table C.2.4 correction φ(α,t0): `[t0 row][α col]`.
    pub fly_ash_table: [[f64; 3]; 5],
    /// Temperature correction constants (Background C-2..C-7):
    /// [8, 103, 100, 20, 40, 0.06, 0.015, 1.2, 1500, 273, 5.12].
    pub temp_consts: [f64; 11],
}

impl Default for Jtg3362CreepShrinkage {
    fn default() -> Self {
        Self {
            coeffs: CreepShrinkageCoefficients::default(),
            method: JtgMethod::StagedTable,
            fcu_k: 50.0,
            fck: 32.4,
            rh: 80.0,
            h_mm: 200.0,
            ts: 3.0,
            fly_ash_percent: 0.0,
            temperature_c: None,
            fcm_a: 0.8,
            fcm_b: 8.0,
            beta_sc: 5.0,
            rh_min: 40.0,
            rh_max: 99.0,
            rh_split: 70.0,
            rh_rep_low: 55.0,
            rh_rep_high: 80.0,
            hs_fcu_threshold: 50.0,
            hs_ref_fck: 32.4,
            hs_correction: true,
            hs_exponent: 0.5,
            eps_cs0_table: [0.529, 0.310],
            phi0_h_axis: [100.0, 200.0, 300.0, 600.0],
            phi0_t0_axis: [3.0, 7.0, 14.0, 28.0, 60.0, 90.0],
            phi0_table: [
                [3.90, 3.50, 3.31, 3.03, 2.83, 2.65, 2.56, 2.44],
                [3.33, 3.00, 2.82, 2.59, 2.41, 2.26, 2.19, 2.08],
                [2.92, 2.62, 2.48, 2.27, 2.12, 1.99, 1.92, 1.83],
                [2.56, 2.30, 2.17, 1.99, 1.86, 1.74, 1.69, 1.60],
                [2.21, 1.99, 1.88, 1.72, 1.61, 1.51, 1.46, 1.39],
                [2.05, 1.84, 1.74, 1.59, 1.49, 1.39, 1.35, 1.28],
            ],
            fly_ash_axis: [10.0, 20.0, 30.0],
            fly_ash_t0_axis: [7.0, 14.0, 28.0, 60.0, 90.0],
            fly_ash_table: [
                [0.80, 0.65, 0.53],
                [0.70, 0.55, 0.45],
                [0.64, 0.50, 0.41],
                [0.60, 0.47, 0.38],
                [0.58, 0.46, 0.37],
            ],
            temp_consts: [
                8.0, 103.0, 100.0, 20.0, 40.0, 0.06, 0.015, 1.2, 1500.0, 273.0, 5.12,
            ],
        }
    }
}

/// Linear interpolation on a sorted axis, clamped at the ends.
pub(crate) fn interp1(axis: &[f64], vals: &[f64], x: f64) -> f64 {
    let n = axis.len();
    if x <= axis[0] {
        return vals[0];
    }
    if x >= axis[n - 1] {
        return vals[n - 1];
    }
    for i in 1..n {
        if x <= axis[i] {
            let r = (x - axis[i - 1]) / (axis[i] - axis[i - 1]);
            return vals[i - 1] + r * (vals[i] - vals[i - 1]);
        }
    }
    vals[n - 1]
}

impl Jtg3362CreepShrinkage {
    /// Provenance of the JTG-specific parameters (see also
    /// [`CreepShrinkageCoefficients::provenance`]).
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Self::default();
        let mut v = vec![
            ParamInfo {
                key: "fcm_a",
                label: "fcm=0.8fcu,k+8 的 0.8",
                unit: "",
                default: d.fcm_a,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "fcm_b",
                label: "fcm=0.8fcu,k+8 的 8",
                unit: "MPa",
                default: d.fcm_b,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "beta_sc",
                label: "βsc 水泥系数",
                unit: "",
                default: d.beta_sc,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "ts",
                label: "收缩开始龄期 ts (3~7 d)",
                unit: "d",
                default: d.ts,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "rh_min",
                label: "RH 下限",
                unit: "%",
                default: d.rh_min,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "rh_max",
                label: "RH 上限",
                unit: "%",
                default: d.rh_max,
                status: Verified,
                source: SRC_JTG_C11,
            },
            ParamInfo {
                key: "rh_split",
                label: "RH 分档界 70%",
                unit: "%",
                default: d.rh_split,
                status: Verified,
                source: SRC_JTG_C12,
            },
            ParamInfo {
                key: "rh_rep_low",
                label: "40≤RH<70 取 55%",
                unit: "%",
                default: d.rh_rep_low,
                status: Verified,
                source: SRC_JTG_C23,
            },
            ParamInfo {
                key: "rh_rep_high",
                label: "70≤RH<99 取 80%",
                unit: "%",
                default: d.rh_rep_high,
                status: Verified,
                source: SRC_JTG_C23,
            },
            ParamInfo {
                key: "hs_fcu_threshold",
                label: "高强修正起点 C50",
                unit: "MPa",
                default: d.hs_fcu_threshold,
                status: Verified,
                source: SRC_JTG_C22,
            },
            ParamInfo {
                key: "hs_ref_fck",
                label: "√(32.4/fck) 的 32.4",
                unit: "MPa",
                default: d.hs_ref_fck,
                status: Verified,
                source: SRC_JTG_C22,
            },
            ParamInfo {
                key: "hs_exponent",
                label: "√ 指数 0.5",
                unit: "",
                default: d.hs_exponent,
                status: Verified,
                source: SRC_JTG_C22,
            },
            ParamInfo {
                key: "eps_cs0_table",
                label: "表C.1.2 εcs0 (0.529/0.310)e-3",
                unit: "1e-3",
                default: d.eps_cs0_table[0],
                status: Verified,
                source: SRC_JTG_C12,
            },
            ParamInfo {
                key: "phi0_table",
                label: "表C.2.2 φ0 (48 值)",
                unit: "",
                default: d.phi0_table[0][0],
                status: Verified,
                source: SRC_JTG_C22,
            },
            ParamInfo {
                key: "fly_ash_table",
                label: "表C.2.4 粉煤灰修正",
                unit: "",
                default: d.fly_ash_table[0][0],
                status: Verified,
                source: SRC_JTG_C24,
            },
            ParamInfo {
                key: "temp_consts",
                label: "温度修正常数 (条文说明 C-1..C-7)",
                unit: "",
                default: d.temp_consts[0],
                status: Partial,
                source: SRC_JTG_BG,
            },
            ParamInfo {
                key: "method.Formula fcu cap",
                label: "公式法 C50 以上 fcm 取 C50 并乘 √(32.4/fck)",
                unit: "",
                default: 50.0,
                status: Partial,
                source: "interpretation of C.1.1 (fcm defined for C25–C50) + Table notes",
            },
            ParamInfo {
                key: "phi0 t0<3 d",
                label: "t0<3 d 按 β(t0) 比值外推",
                unit: "",
                default: 3.0,
                status: Partial,
                source: "extension of C.2.3 note (code gives the rule only for t0>90 d)",
            },
        ];
        v.extend(CreepShrinkageCoefficients::provenance());
        v
    }

    fn high_rh(&self) -> bool {
        self.rh >= self.rh_split
    }

    /// RH used for βH / βRH: bucketed (StagedTable) or actual (Formula),
    /// clamped to [rh_min, rh_max].
    pub fn rh_effective(&self) -> f64 {
        match self.method {
            JtgMethod::StagedTable => {
                if self.high_rh() {
                    self.rh_rep_high
                } else {
                    self.rh_rep_low
                }
            }
            JtgMethod::Formula => self.rh.clamp(self.rh_min, self.rh_max),
        }
    }

    /// C50+ reduction factor √(32.4/fck) (1 below C50 or when disabled).
    pub fn high_strength_factor(&self) -> f64 {
        if self.hs_correction && self.fcu_k >= self.hs_fcu_threshold && self.fck > 0.0 {
            (self.hs_ref_fck / self.fck).powf(self.hs_exponent).min(1.0)
        } else {
            1.0
        }
    }

    /// fcm used by the Formula method (MPa).
    pub fn fcm(&self) -> f64 {
        let fcu = if self.hs_correction {
            self.fcu_k.min(self.hs_fcu_threshold)
        } else {
            self.fcu_k
        };
        self.fcm_a * fcu + self.fcm_b
    }

    fn temp_t(&self) -> Option<f64> {
        self.temperature_c
    }

    /// βH with optional temperature correction (C-6/C-7).
    pub fn beta_h(&self) -> f64 {
        let bh = self.coeffs.beta_h(self.rh_effective(), self.h_mm);
        match self.temp_t() {
            Some(t) => {
                let c = &self.temp_consts;
                bh * (c[8] / (c[9] + t) - c[10]).exp()
            }
            None => bh,
        }
    }

    /// Fly-ash correction φ(α,t0) (Table C.2.4, linear interpolation; 1.0
    /// when α = 0; t0 clamped to the table range).
    pub fn fly_ash_factor(&self, t0: f64) -> f64 {
        if self.fly_ash_percent <= 0.0 {
            return 1.0;
        }
        let col: Vec<f64> = self
            .fly_ash_table
            .iter()
            .map(|row| {
                // α between 0 and 10 %: interpolate from 1.0 at 0 %.
                let ax = [
                    0.0,
                    self.fly_ash_axis[0],
                    self.fly_ash_axis[1],
                    self.fly_ash_axis[2],
                ];
                let vals = [1.0, row[0], row[1], row[2]];
                interp1(&ax, &vals, self.fly_ash_percent)
            })
            .collect();
        interp1(&self.fly_ash_t0_axis, &col, t0)
    }

    /// Notional creep coefficient by formula (C.2.1-2) for given RH, fcm.
    fn phi0_formula(&self, t0: f64, rh: f64, fcm: f64) -> f64 {
        let mut phi_rh = self.coeffs.phi_rh(rh, self.h_mm);
        if let Some(t) = self.temp_t() {
            let c = &self.temp_consts;
            let phi_t = (c[6] * (t - c[3])).exp();
            phi_rh = phi_t + (phi_rh - 1.0) * phi_t.powf(c[7]);
        }
        phi_rh * self.coeffs.beta_fcm(fcm) * self.coeffs.beta_t0(t0)
    }

    /// Table C.2.2 lookup (bilinear in h and t0; t0 outside [3, 90] by the
    /// β(t0) ratio rule of the C.2.3 note).
    pub fn phi0_from_table(&self, t0: f64) -> f64 {
        let b = if self.high_rh() { 4 } else { 0 };
        let at_row = |r: usize| {
            let vals = [
                self.phi0_table[r][b],
                self.phi0_table[r][b + 1],
                self.phi0_table[r][b + 2],
                self.phi0_table[r][b + 3],
            ];
            interp1(&self.phi0_h_axis, &vals, self.h_mm)
        };
        let col: Vec<f64> = (0..6).map(at_row).collect();
        let t_lo = self.phi0_t0_axis[0];
        let t_hi = self.phi0_t0_axis[5];
        if t0 > t_hi {
            col[5] * self.coeffs.beta_t0(t0) / self.coeffs.beta_t0(t_hi)
        } else if t0 < t_lo {
            col[0] * self.coeffs.beta_t0(t0) / self.coeffs.beta_t0(t_lo)
        } else {
            interp1(&self.phi0_t0_axis, &col, t0)
        }
    }

    /// Notional shrinkage coefficient εcs0 (positive).
    pub fn eps_cs0(&self) -> f64 {
        let base = match self.method {
            JtgMethod::StagedTable => {
                let v = if self.high_rh() {
                    self.eps_cs0_table[1]
                } else {
                    self.eps_cs0_table[0]
                };
                match self.temp_t() {
                    None => v * 1e-3,
                    Some(_) => {
                        // Re-evaluate on the C40 basis to apply βsT.
                        let fcm40 = self.fcm_a * 40.0 + self.fcm_b;
                        self.coeffs.eps_s(fcm40, self.beta_sc) * self.beta_rh_t()
                    }
                }
            }
            JtgMethod::Formula => self.coeffs.eps_s(self.fcm(), self.beta_sc) * self.beta_rh_t(),
        };
        base * self.high_strength_factor()
    }

    fn beta_rh_t(&self) -> f64 {
        let rh = self.rh_effective();
        let b = self.coeffs.beta_rh(rh);
        match self.temp_t() {
            Some(t) => {
                let c = &self.temp_consts;
                let bst = 1.0 + (c[0] / (c[1] - c[2] * rh / self.coeffs.rh0)) * ((t - c[3]) / c[4]);
                b * bst
            }
            None => b,
        }
    }

    fn a_st(&self) -> f64 {
        let a = self.coeffs.beta_s_denominator(self.h_mm);
        match self.temp_t() {
            Some(t) => a * (-self.temp_consts[5] * (t - self.temp_consts[3])).exp(),
            None => a,
        }
    }

    /// βs(t − ts).
    pub fn beta_s(&self, dt: f64) -> f64 {
        self.coeffs.beta_s_with(dt, self.a_st())
    }

    /// Total shrinkage εcs(t, ts) (C.1.1-1), positive = shortening.
    pub fn shrinkage_total(&self, t: f64) -> f64 {
        self.eps_cs0() * self.beta_s(t - self.ts)
    }

    /// Shrinkage from t0 to t, εcs(t,t0) = εcs0·[βs(t−ts) − βs(t0−ts)]
    /// (C.1.3), positive = shortening.  Zero for `t <= t0`.
    pub fn shrinkage_strain(&self, t: f64, t0: f64) -> f64 {
        if t <= t0 {
            return 0.0;
        }
        self.shrinkage_total(t) - self.shrinkage_total(t0.max(self.ts))
    }
}

impl ProductCreepModel for Jtg3362CreepShrinkage {
    fn phi0(&self, t0: f64) -> f64 {
        let base = match self.method {
            JtgMethod::StagedTable => match self.temp_t() {
                None => self.phi0_from_table(t0),
                Some(_) => {
                    let fcm40 = self.fcm_a * 40.0 + self.fcm_b;
                    self.phi0_formula(t0, self.rh_effective(), fcm40)
                }
            },
            JtgMethod::Formula => self.phi0_formula(t0, self.rh_effective(), self.fcm()),
        };
        base * self.high_strength_factor() * self.fly_ash_factor(t0)
    }

    fn beta_c(&self, dt: f64) -> f64 {
        self.coeffs.beta_c(dt, self.beta_h())
    }
}

/// JTG 3362-2018 Table 3.1.3 characteristic axial compressive strength fck
/// (MPa) for grade C25…C80 (`fcu_k` = 25…80, step 5).  Linear interpolation
/// between grades; clamped outside.  Verified (MoT English edition).
pub fn jtg3362_fck(fcu_k: f64) -> f64 {
    const AX: [f64; 12] = [
        25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0,
    ];
    const FCK: [f64; 12] = [
        16.7, 20.1, 23.4, 26.8, 29.6, 32.4, 35.5, 38.5, 41.5, 44.5, 47.4, 50.2,
    ];
    interp1(&AX, &FCK, fcu_k)
}

// ---------------------------------------------------------------------------
// CEB-FIP Model Code 1990
// ---------------------------------------------------------------------------

/// MC90 cement class.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CementClass {
    /// Slowly hardening.
    Sl,
    /// Normal hardening.
    #[default]
    N,
    /// Rapid hardening.
    R,
    /// Rapid hardening high strength.
    Rs,
}

/// CEB-FIP MC1990 creep / shrinkage / strength-development parameters.
#[derive(Debug, Clone, PartialEq)]
pub struct CebFip1990CreepShrinkage {
    /// Shared coefficients.
    pub coeffs: CreepShrinkageCoefficients,
    /// Characteristic cylinder strength fck (MPa).
    pub fck: f64,
    /// Δf in fcm = fck + Δf (8 MPa).
    pub delta_f: f64,
    /// RH (%).
    pub rh: f64,
    /// Notional size (mm).
    pub h_mm: f64,
    /// Age at start of drying ts (d).
    pub ts: f64,
    /// Cement class.
    pub cement: CementClass,
    /// Constant curing/ambient temperature (°C) for maturity; `None` = 20 °C
    /// (no adjustment).
    pub temperature_c: Option<f64>,
    /// βsc for [SL, N, R, RS] = [4, 5, 5, 8].
    pub beta_sc: [f64; 4],
    /// α for the cement-type adjusted loading age [SL, N, R, RS] =
    /// [−1, 0, 0, 1].
    pub alpha_cement: [f64; 4],
    /// s for βcc(t) [SL, N, R, RS] = [0.38, 0.25, 0.25, 0.20].
    pub s_cement: [f64; 4],
    /// Constants of the adjusted age t0 = t0,T·[9/(2+(t0,T/t1)^1.2)+1]^α ≥ 0.5:
    /// [9, 2, 1.2, 1, 0.5].
    pub t0_adj: [f64; 5],
    /// Maturity constants t_T = Δt·exp(13.65 − 4000/(273+T)): [13.65, 4000, 273].
    pub maturity: [f64; 3],
    /// βRH for RH ≥ 99 % (+0.25, swelling) and the 99 % switch.
    pub beta_rh_wet: [f64; 2],
    /// Eci = a·(fcm/fcm0)^(1/3): [21500 MPa, 1/3].
    pub eci: [f64; 2],
    /// Exponent 0.5 of βE = βcc^0.5 and 28 d reference of βcc: [0.5, 28].
    pub beta_e: [f64; 2],
    /// Temperature factor of βH: βT = exp(1500/(273+T) − 5.12): [1500, 273, 5.12].
    pub temp_beta_h: [f64; 3],
    /// Exponent 0.5 of βcc's (28/t)^0.5.
    pub beta_cc_n: f64,
}

impl Default for CebFip1990CreepShrinkage {
    fn default() -> Self {
        Self {
            coeffs: CreepShrinkageCoefficients::default(),
            fck: 35.0,
            delta_f: 8.0,
            rh: 80.0,
            h_mm: 200.0,
            ts: 3.0,
            cement: CementClass::N,
            temperature_c: None,
            beta_sc: [4.0, 5.0, 5.0, 8.0],
            alpha_cement: [-1.0, 0.0, 0.0, 1.0],
            s_cement: [0.38, 0.25, 0.25, 0.20],
            t0_adj: [9.0, 2.0, 1.2, 1.0, 0.5],
            maturity: [13.65, 4000.0, 273.0],
            beta_rh_wet: [0.25, 99.0],
            eci: [21500.0, 1.0 / 3.0],
            beta_e: [0.5, 28.0],
            temp_beta_h: [1500.0, 273.0, 5.12],
            beta_cc_n: 0.5,
        }
    }
}

impl CebFip1990CreepShrinkage {
    /// Provenance of MC90-specific parameters.
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Self::default();
        vec![
            ParamInfo {
                key: "delta_f",
                label: "fcm = fck + 8",
                unit: "MPa",
                default: d.delta_f,
                status: VerifiedSecondary,
                source: SRC_MC90_SOF,
            },
            ParamInfo {
                key: "beta_sc",
                label: "βsc SL/N/R/RS = 4/5/5/8",
                unit: "",
                default: d.beta_sc[1],
                status: VerifiedSecondary,
                source: SRC_MC90_PGS,
            },
            ParamInfo {
                key: "s_cement",
                label: "βcc s SL/N/R/RS = 0.38/0.25/0.25/0.20",
                unit: "",
                default: d.s_cement[1],
                status: VerifiedSecondary,
                source: SRC_MC90_PGS,
            },
            ParamInfo {
                key: "alpha_cement[N]",
                label: "α (N/R) = 0",
                unit: "",
                default: 0.0,
                status: VerifiedSecondary,
                source: SRC_MC90_SOF,
            },
            ParamInfo {
                key: "alpha_cement[SL,RS]",
                label: "α SL=−1, RS=+1",
                unit: "",
                default: -1.0,
                status: Partial,
                source: SRC_MC90_MEM,
            },
            ParamInfo {
                key: "t0_adj",
                label: "调整龄期 9/(2+t^1.2)+1, ≥0.5 d",
                unit: "",
                default: d.t0_adj[0],
                status: VerifiedSecondary,
                source: SRC_MC90_SOF,
            },
            ParamInfo {
                key: "maturity",
                label: "等效龄期 13.65, 4000, 273",
                unit: "",
                default: d.maturity[0],
                status: VerifiedSecondary,
                source: SRC_MC90_SOF,
            },
            ParamInfo {
                key: "beta_rh_wet",
                label: "RH≥99% βRH=+0.25",
                unit: "",
                default: d.beta_rh_wet[0],
                status: Partial,
                source: SRC_MC90_MEM,
            },
            ParamInfo {
                key: "eci",
                label: "Eci = 2.15e4·(fcm/10)^(1/3)",
                unit: "MPa",
                default: d.eci[0],
                status: VerifiedSecondary,
                source: "MDPI Buildings 2026,16,2228 Eq.(2) quoting CEB-FIP 1990",
            },
            ParamInfo {
                key: "temp_beta_h",
                label: "βT = exp(1500/(273+T) − 5.12)",
                unit: "",
                default: d.temp_beta_h[0],
                status: Partial,
                source: SRC_JTG_BG,
            },
            ParamInfo {
                key: "beta_cc_n",
                label: "βcc (28/t)^0.5",
                unit: "",
                default: d.beta_cc_n,
                status: VerifiedSecondary,
                source: SRC_MC90_PGS,
            },
            ParamInfo {
                key: "beta_e",
                label: "βE = βcc^0.5",
                unit: "",
                default: d.beta_e[0],
                status: Partial,
                source: SRC_MC90_MEM,
            },
        ]
    }

    fn ci(&self) -> usize {
        match self.cement {
            CementClass::Sl => 0,
            CementClass::N => 1,
            CementClass::R => 2,
            CementClass::Rs => 3,
        }
    }

    /// fcm (MPa).
    pub fn fcm(&self) -> f64 {
        self.fck + self.delta_f
    }

    /// Temperature-adjusted age (maturity) for a constant temperature.
    pub fn adjusted_age(&self, t: f64) -> f64 {
        match self.temperature_c {
            None => t,
            Some(tc) => t * (self.maturity[0] - self.maturity[1] / (self.maturity[2] + tc)).exp(),
        }
    }

    /// Loading age adjusted for temperature and cement type (Eq. 2.1-71).
    pub fn adjusted_loading_age(&self, t0: f64) -> f64 {
        let t0t = self.adjusted_age(t0);
        let a = self.alpha_cement[self.ci()];
        let c = &self.t0_adj;
        let v = t0t * (c[0] / (c[1] + (t0t / self.coeffs.t1).powf(c[2])) + c[3]).powf(a);
        v.max(c[4])
    }

    /// βcc(t) = exp{s[1 − (28/t)^0.5]} (Eq. 2.1-53), t = (adjusted) age.
    pub fn beta_cc(&self, t: f64) -> f64 {
        let s = self.s_cement[self.ci()];
        let te = self.adjusted_age(t).max(1e-9);
        (s * (1.0 - (self.beta_e[1] / (te / self.coeffs.t1)).powf(self.beta_cc_n))).exp()
    }

    /// Mean strength at age t: fcm(t) = βcc(t)·fcm.
    pub fn fcm_at(&self, t: f64) -> f64 {
        self.beta_cc(t) * self.fcm()
    }

    /// 28-day tangent modulus Eci (MPa).
    pub fn ec28(&self) -> f64 {
        self.eci[0] * (self.fcm() / self.coeffs.fcm0).powf(self.eci[1])
    }

    /// Modulus at age t: Eci(t) = βcc(t)^0.5·Eci.
    pub fn ec_at(&self, t: f64) -> f64 {
        self.beta_cc(t).powf(self.beta_e[0]) * self.ec28()
    }

    /// εcs0 (positive = shrinkage; negative = swelling for RH ≥ 99 %).
    pub fn eps_cs0(&self) -> f64 {
        let beta_rh = if self.rh >= self.beta_rh_wet[1] {
            -self.beta_rh_wet[0]
        } else {
            self.coeffs.beta_rh(self.rh)
        };
        self.coeffs.eps_s(self.fcm(), self.beta_sc[self.ci()]) * beta_rh
    }

    /// Total shrinkage εcs(t,ts), positive = shortening.
    pub fn shrinkage_total(&self, t: f64) -> f64 {
        self.eps_cs0() * self.coeffs.beta_s(t - self.ts, self.h_mm)
    }

    /// Shrinkage from t0 to t (positive = shortening).
    pub fn shrinkage_strain(&self, t: f64, t0: f64) -> f64 {
        if t <= t0 {
            return 0.0;
        }
        self.shrinkage_total(t) - self.shrinkage_total(t0.max(self.ts))
    }
}

impl ProductCreepModel for CebFip1990CreepShrinkage {
    fn phi0(&self, t0: f64) -> f64 {
        self.coeffs.phi_rh(self.rh, self.h_mm)
            * self.coeffs.beta_fcm(self.fcm())
            * self.coeffs.beta_t0(self.adjusted_loading_age(t0))
    }
    fn beta_c(&self, dt: f64) -> f64 {
        let bh = self.coeffs.beta_h(self.rh, self.h_mm);
        let bh = match self.temperature_c {
            Some(t) => {
                let c = &self.temp_beta_h;
                bh * (c[0] / (c[1] + t) - c[2]).exp()
            }
            None => bh,
        };
        self.coeffs.beta_c(dt, bh)
    }
}

// ---------------------------------------------------------------------------
// Compliance, effective moduli, ageing coefficient
// ---------------------------------------------------------------------------

/// Creep compliance J(t,t0) = 1/Ec(t0) + φ(t,t0)/Ec28 (φ referred to Ec28).
pub fn compliance(phi: f64, ec_t0: f64, ec28: f64) -> f64 {
    1.0 / ec_t0 + phi / ec28
}

/// φ referred to Ec(t0): φ* = φ·Ec(t0)/Ec28.
pub fn phi_referred_to_t0(phi: f64, ec_t0: f64, ec28: f64) -> f64 {
    phi * ec_t0 / ec28
}

/// Effective modulus Ec(t0)/(1+φ*).
pub fn effective_modulus(phi: f64, ec_t0: f64, ec28: f64) -> f64 {
    ec_t0 / (1.0 + phi_referred_to_t0(phi, ec_t0, ec28))
}

/// Age-adjusted effective modulus Ec(t0)/(1+χφ*) (Trost–Bažant).
pub fn age_adjusted_effective_modulus(phi: f64, chi: f64, ec_t0: f64, ec28: f64) -> f64 {
    ec_t0 / (1.0 + chi * phi_referred_to_t0(phi, ec_t0, ec28))
}

/// Method for the ageing coefficient χ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AgingCoefficientMethod {
    /// Constant χ (common approximation 0.8).
    Constant(f64),
    /// From the relaxation function R(t,t0) solved step-by-step from the
    /// Volterra equation (Bažant 1972); `steps_per_decade` log-spaced steps.
    RelaxationFunction {
        /// Number of time steps per log10 decade of (t − t0).
        steps_per_decade: usize,
    },
}

impl Default for AgingCoefficientMethod {
    fn default() -> Self {
        AgingCoefficientMethod::Constant(0.8)
    }
}

/// Log-spaced times t0 < t_1 < … < t_n = t with first step `dt_first`.
pub fn log_time_grid(t0: f64, t: f64, steps_per_decade: usize, dt_first: f64) -> Vec<f64> {
    let mut v = vec![t0];
    if t <= t0 {
        return v;
    }
    let span = t - t0;
    let d0 = dt_first.min(span);
    let decades = (span / d0).log10().max(0.0);
    let n = ((decades * steps_per_decade as f64).ceil() as usize).max(1);
    for i in 0..=n {
        let x = d0 * (span / d0).powf(i as f64 / n as f64);
        v.push(t0 + x);
    }
    v.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    v
}

/// Relaxation function R(t_k, t0) for a unit imposed strain at `t0`, on the
/// returned time grid (Bažant 1972 trapezoidal step-by-step solution of
/// Σ ΔR_j J = 1).  `j(t, t')` is the compliance function.
pub fn relaxation_function(
    j: &dyn Fn(f64, f64) -> f64,
    t0: f64,
    t: f64,
    steps_per_decade: usize,
) -> (Vec<f64>, Vec<f64>) {
    let grid = log_time_grid(t0, t, steps_per_decade, 0.01);
    let n = grid.len();
    let mut dr = vec![0.0; n];
    let mut r = vec![0.0; n];
    dr[0] = 1.0 / j(grid[0], grid[0]);
    r[0] = dr[0];
    for k in 1..n {
        let tk = grid[k];
        let mut s = dr[0] * j(tk, grid[0]);
        for m in 1..k {
            s += dr[m] * 0.5 * (j(tk, grid[m]) + j(tk, grid[m - 1]));
        }
        let coef = 0.5 * (j(tk, grid[k]) + j(tk, grid[k - 1]));
        dr[k] = (1.0 - s) / coef;
        r[k] = r[k - 1] + dr[k];
    }
    (grid, r)
}

/// Ageing coefficient χ(t,t0).
///
/// `phi` is φ(t,t0) referred to Ec28; `ec(t)` the modulus development.
/// For the relaxation method χ = 1/(1 − R/Ec(t0)) − 1/φ*, φ* referred to
/// Ec(t0).
pub fn aging_coefficient(
    phi: &dyn Fn(f64, f64) -> f64,
    ec: &dyn Fn(f64) -> f64,
    ec28: f64,
    t0: f64,
    t: f64,
    method: AgingCoefficientMethod,
) -> f64 {
    match method {
        AgingCoefficientMethod::Constant(c) => c,
        AgingCoefficientMethod::RelaxationFunction { steps_per_decade } => {
            let j = |a: f64, b: f64| compliance(phi(a, b), ec(b), ec28);
            let (_, r) = relaxation_function(&j, t0, t, steps_per_decade.max(4));
            let e0 = ec(t0);
            let ps = phi_referred_to_t0(phi(t, t0), e0, ec28);
            if ps <= 0.0 {
                return 1.0;
            }
            let rt = *r.last().unwrap_or(&e0);
            1.0 / (1.0 - rt / e0) - 1.0 / ps
        }
    }
}

// ---------------------------------------------------------------------------
// Dirichlet (Prony) series and exponential algorithm
// ---------------------------------------------------------------------------

/// Dirichlet series f(ξ) ≈ Σ a_i·(1 − exp(−ξ/τ_i)).
#[derive(Debug, Clone, PartialEq)]
pub struct DirichletSeries {
    /// Retardation times τ_i (d).
    pub tau: Vec<f64>,
    /// Coefficients a_i (≥ 0).
    pub a: Vec<f64>,
}

/// Options for [`DirichletSeries::fit`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DirichletFitOptions {
    /// Smallest τ (d).
    pub tau_min: f64,
    /// Largest τ (d).
    pub tau_max: f64,
    /// τ per decade (1 is the classic Bažant choice; 2 is more accurate).
    pub tau_per_decade: usize,
    /// Fit range of ξ = t − t0: [xi_min, xi_max] (d).
    pub xi_min: f64,
    /// Upper end of the fit range (d).
    pub xi_max: f64,
    /// Sample points per decade.
    pub samples_per_decade: usize,
    /// Weight samples relatively (1/f) instead of absolutely.
    pub relative_weight: bool,
}

impl Default for DirichletFitOptions {
    fn default() -> Self {
        Self {
            tau_min: 0.01,
            tau_max: 1e5,
            tau_per_decade: 2,
            xi_min: 0.01,
            xi_max: 3.0e4,
            samples_per_decade: 12,
            relative_weight: false,
        }
    }
}

impl DirichletSeries {
    /// Evaluate f(ξ).
    pub fn eval(&self, xi: f64) -> f64 {
        if xi <= 0.0 {
            return 0.0;
        }
        self.tau
            .iter()
            .zip(&self.a)
            .map(|(t, a)| a * (1.0 - (-xi / t).exp()))
            .sum()
    }

    /// Asymptotic value Σ a_i.
    pub fn sum(&self) -> f64 {
        self.a.iter().sum()
    }

    /// Non-negative least-squares fit of `f(ξ)` (Lawson–Hanson NNLS).
    pub fn fit(f: &dyn Fn(f64) -> f64, opt: &DirichletFitOptions) -> Self {
        let dec_t = (opt.tau_max / opt.tau_min).log10();
        let nt = ((dec_t * opt.tau_per_decade as f64).round() as usize).max(1) + 1;
        let tau: Vec<f64> = (0..nt)
            .map(|i| opt.tau_min * 10f64.powf(i as f64 / opt.tau_per_decade as f64))
            .collect();
        let dec_x = (opt.xi_max / opt.xi_min).log10();
        let ns = ((dec_x * opt.samples_per_decade as f64).ceil() as usize).max(nt) + 1;
        let xs: Vec<f64> = (0..ns)
            .map(|i| opt.xi_min * (opt.xi_max / opt.xi_min).powf(i as f64 / (ns - 1) as f64))
            .collect();
        let mut amat = vec![vec![0.0; nt]; ns];
        let mut b = vec![0.0; ns];
        for (r, &x) in xs.iter().enumerate() {
            let fx = f(x);
            let w = if opt.relative_weight && fx.abs() > 1e-12 {
                1.0 / fx.abs()
            } else {
                1.0
            };
            for (c, &t) in tau.iter().enumerate() {
                amat[r][c] = w * (1.0 - (-x / t).exp());
            }
            b[r] = w * fx;
        }
        let a = nnls(&amat, &b);
        Self { tau, a }
    }
}

/// Lawson–Hanson non-negative least squares (small dense problems).
pub fn nnls(a: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let m = a.len();
    let n = if m > 0 { a[0].len() } else { 0 };
    let mut x = vec![0.0; n];
    let mut passive = vec![false; n];
    let resid = |x: &[f64]| -> Vec<f64> {
        (0..m)
            .map(|i| b[i] - (0..n).map(|j| a[i][j] * x[j]).sum::<f64>())
            .collect()
    };
    let grad = |r: &[f64]| -> Vec<f64> {
        (0..n)
            .map(|j| (0..m).map(|i| a[i][j] * r[i]).sum::<f64>())
            .collect()
    };
    let ls_passive = |passive: &[bool]| -> Vec<f64> {
        let idx: Vec<usize> = (0..n).filter(|&j| passive[j]).collect();
        let k = idx.len();
        let mut ata = vec![vec![0.0; k]; k];
        let mut atb = vec![0.0; k];
        for (p, &jp) in idx.iter().enumerate() {
            for (q, &jq) in idx.iter().enumerate() {
                ata[p][q] = (0..m).map(|i| a[i][jp] * a[i][jq]).sum();
            }
            atb[p] = (0..m).map(|i| a[i][jp] * b[i]).sum();
        }
        let sol = solve_dense(ata, atb);
        let mut z = vec![0.0; n];
        for (p, &jp) in idx.iter().enumerate() {
            z[jp] = sol[p];
        }
        z
    };
    let scale: f64 = b.iter().map(|v| v.abs()).fold(0.0, f64::max).max(1e-300);
    let tol = 1e-12 * scale;
    for _outer in 0..(3 * n + 10) {
        let w = grad(&resid(&x));
        let mut best = None;
        let mut wmax = tol;
        for j in 0..n {
            if !passive[j] && w[j] > wmax {
                wmax = w[j];
                best = Some(j);
            }
        }
        let Some(jb) = best else { break };
        passive[jb] = true;
        for _inner in 0..(3 * n + 10) {
            let z = ls_passive(&passive);
            if (0..n).all(|j| !passive[j] || z[j] > 0.0) {
                x = z;
                break;
            }
            let mut alpha = 1.0f64;
            for j in 0..n {
                if passive[j] && z[j] <= 0.0 {
                    let d = x[j] - z[j];
                    if d > 0.0 {
                        alpha = alpha.min(x[j] / d);
                    }
                }
            }
            for j in 0..n {
                x[j] += alpha * (z[j] - x[j]);
                if passive[j] && x[j] <= 1e-15 {
                    passive[j] = false;
                    x[j] = 0.0;
                }
            }
        }
    }
    x
}

fn solve_dense(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for c in 0..n {
        let mut p = c;
        for r in c + 1..n {
            if a[r][c].abs() > a[p][c].abs() {
                p = r;
            }
        }
        a.swap(c, p);
        b.swap(c, p);
        let d = a[c][c];
        if d.abs() < 1e-300 {
            continue;
        }
        for r in c + 1..n {
            let f = a[r][c] / d;
            if f != 0.0 {
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for c in (0..n).rev() {
        let mut s = b[c];
        for k in c + 1..n {
            s -= a[c][k] * x[k];
        }
        x[c] = if a[c][c].abs() < 1e-300 {
            0.0
        } else {
            s / a[c][c]
        };
    }
    x
}

/// How a stress increment is applied within a time step.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IncrementMode {
    /// Δσ applied instantaneously at the end of the step (step history);
    /// exact for step-wise stress histories.
    #[default]
    Step,
    /// σ varies linearly over the step (Zienkiewicz–Watson / Bažant–Wu
    /// λ-factor); ageing amplitude φ0 at the step mid-point.
    Linear,
}

/// Internal state of the exponential (Dirichlet-series) creep algorithm
/// for one stress point.  Creep strain is referred to Ec28:
/// ε_cr(t) = (1/Ec28)·Σ_j Δσ_j·φ0(t_j)·βc(t − t_j).
#[derive(Debug, Clone, PartialEq)]
pub struct ExponentialCreepState {
    /// Time of the last update (d).
    pub time: f64,
    /// Hidden variables γ_i = Σ_j Δσ_j φ0(t_j) e^{−(t−t_j)/τ_i}.
    pub gamma: Vec<f64>,
    /// Σ_j Δσ_j φ0(t_j).
    pub total: f64,
}

impl ExponentialCreepState {
    /// New zero state at time `t_start`.
    pub fn new(series: &DirichletSeries, t_start: f64) -> Self {
        Self {
            time: t_start,
            gamma: vec![0.0; series.tau.len()],
            total: 0.0,
        }
    }

    /// Creep strain at the current time.
    pub fn creep_strain(&self, series: &DirichletSeries, ec28: f64) -> f64 {
        let s: f64 = series.a.iter().zip(&self.gamma).map(|(a, g)| a * g).sum();
        (series.sum() * self.total - s) / ec28
    }

    /// Advance to `t_new` and apply stress increment `dsigma` (with
    /// amplitude `phi0_at` = φ0 at the application age).  Returns the creep
    /// strain at `t_new`.
    pub fn advance(
        &mut self,
        series: &DirichletSeries,
        t_new: f64,
        dsigma: f64,
        phi0_at: f64,
        mode: IncrementMode,
        ec28: f64,
    ) -> f64 {
        let dt = (t_new - self.time).max(0.0);
        for (g, &tau) in self.gamma.iter_mut().zip(&series.tau) {
            let e = (-dt / tau).exp();
            let lam = match mode {
                IncrementMode::Step => 1.0,
                IncrementMode::Linear => {
                    if dt > 0.0 {
                        tau / dt * (1.0 - e)
                    } else {
                        1.0
                    }
                }
            };
            *g = *g * e + dsigma * phi0_at * lam;
        }
        self.total += dsigma * phi0_at;
        self.time = t_new;
        self.creep_strain(series, ec28)
    }
}

/// Creep strain by the exponential algorithm for a scalar step-wise stress
/// history: increments `dsigma[i]` applied at `times[i]` (ascending);
/// returns ε_cr at each `times[i]` (just after the increment, which itself
/// has no creep yet).
pub fn exponential_creep_history<M: ProductCreepModel>(
    model: &M,
    series: &DirichletSeries,
    times: &[f64],
    dsigma: &[f64],
    ec28: f64,
) -> Vec<f64> {
    let mut out = Vec::with_capacity(times.len());
    if times.is_empty() {
        return out;
    }
    let mut st = ExponentialCreepState::new(series, times[0]);
    for (i, &t) in times.iter().enumerate() {
        out.push(st.advance(
            series,
            t,
            dsigma[i],
            model.phi0(t),
            IncrementMode::Step,
            ec28,
        ));
    }
    out
}

/// Direct superposition (reference) creep strain at time `t` for step
/// increments: ε_cr(t) = Σ Δσ_i·φ(t,t_i)/Ec28.
pub fn superposition_creep_strain(
    phi: &dyn Fn(f64, f64) -> f64,
    times: &[f64],
    dsigma: &[f64],
    ec28: f64,
    t: f64,
) -> f64 {
    times
        .iter()
        .zip(dsigma)
        .filter(|(ti, _)| **ti <= t)
        .map(|(ti, ds)| ds * phi(t, *ti) / ec28)
        .sum()
}

/// Total stress-dependent strain by superposition: Σ Δσ_i·J(t,t_i).
pub fn superposition_total_strain(
    j: &dyn Fn(f64, f64) -> f64,
    times: &[f64],
    dsigma: &[f64],
    t: f64,
) -> f64 {
    times
        .iter()
        .zip(dsigma)
        .filter(|(ti, _)| **ti <= t)
        .map(|(ti, ds)| ds * j(t, *ti))
        .sum()
}

#[cfg(test)]
#[path = "time_dependent_tests.rs"]
mod tests;
