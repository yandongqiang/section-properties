//! JTG 3362-2018 section design checks for reinforced and prestressed
//! concrete flexural / torsion / eccentric members (Civil NX *Design › PSC Design*, roadmap P9).
//!
//! Pure functions on one section and one set of internal forces; the app
//! collects forces from the analysis and loops over design positions.
//!
//! **Units:** N, mm, MPa (= N/mm²), N·mm.  Moments are *sagging positive*
//! (bottom fibre in tension); a hogging moment is designed by flipping the
//! section ([`DesignSection::flipped`]).  Stresses in the serviceability
//! checks follow JTG §6.3.3: **compression positive**.
//!
//! Every clause was read from the official English edition (Ministry of
//! Transport, JTG 3362-2018(EN), xxgk.mot.gov.cn
//! `P020250113407723394396.pdf`); formulas with radicals were checked on the
//! rendered pages.  Every code coefficient lives in [`DesignCoefficients`]
//! with its provenance ([`DesignCoefficients::provenance`]) so the GUI can
//! edit / reset it.
//!
//! The section is a general polygon (outer loop + holes), so rectangular,
//! T / I and box sections are all handled by the same rectangular-stress-
//! block integration; for a T section with the flange in compression this
//! is exactly Eq. (5.2.3-2/-3) (tested), for boxes it is the "may be
//! calculated with reference to this clause" note of §5.2.3.

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_EN: &str = "JTG 3362-2018 (MoT English edition JTG 3362-2018(EN), xxgk.mot.gov.cn P020250113407723394396.pdf)";
const SRC_313: &str = "JTG 3362-2018 Table 3.1.3 (fck, ftk) / 3.1.4 (fcd, ftd) / 3.1.5 (Ec)";
const SRC_323: &str =
    "JTG 3362-2018 Table 3.2.2-1, 3.2.3-1 (fsk, fsd, f'sd), 3.2.3-2 (fpd, f'pd), 3.2.4 (Es, Ep)";
const SRC_512: &str = "JTG 3362-2018 §5.1.2 (γ0 = 1.1 / 1.0 / 0.9 for safety levels 1 / 2 / 3)";
const SRC_514: &str = "JTG 3362-2018 Table 5.1.4 (β), §5.1.5 (εcu), Table 5.2.1 (ξb)";
const SRC_529: &str = "JTG 3362-2018 §5.2.9 Eq.(5.2.9-1..3) (page image checked for the radicals)";
const SRC_5211: &str = "JTG 3362-2018 §5.2.11 / §5.2.12 Eq.(5.2.11), (5.2.12) (page image checked)";
const SRC_631: &str =
    "JTG 3362-2018 §6.3.1 Eq.(6.3.1-1..6) (normal / inclined section crack resistance)";
const SRC_642: &str = "JTG 3362-2018 Table 6.4.2 (crack width limits), §6.4.3 Eq.(6.4.3) C1/C2/C3";
const SRC_652: &str = "JTG 3362-2018 §6.5.2 (B0 = 0.95EcI0, γ = 2S0/W0), §6.5.3 (ηθ, L/600, L/300), §6.5.4 (2.0), §6.5.5 (L/1600)";
const SRC_715: &str =
    "JTG 3362-2018 §7.1.5 (0.5fck, 0.65fpk / 0.60fpk ext. / 0.75fpk bars), §7.1.6 (0.6fck, 0.5ftk)";
const SRC_728: &str =
    "JTG 3362-2018 §7.2.8 (σtcc ≤ 0.70f'ck; σtct ≤ 0.70f'tk / 1.15f'tk), §7.2.4 (RC 0.80f'ck)";
const SRC_D60: &str =
    "JTG D60-2015 §4.1.5 (secondary prestress effect factor) — not verified against the code text";
const SRC_55: &str = "JTG 3362-2018 §5.5 torsion / §5.3 eccentric compression style, coefficients from secondary sources (JTG D62-2004 / GB 50010-2010 §6.2/§6.4 analogues) — not verified against the JTG 3362 text, partial";

// ── Materials ───────────────────────────────────────────────────────────

/// Concrete strength classes of Table 3.1.3 (fcu,k, MPa).
pub const CONCRETE_GRADES: [f64; 12] = [
    25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0,
];
const FCK: [f64; 12] = [
    16.7, 20.1, 23.4, 26.8, 29.6, 32.4, 35.5, 38.5, 41.5, 44.5, 47.4, 50.2,
];
// C40 ftk: the English edition prints 2.51 (same as C45, a typesetting
// slip); the Chinese original Table 3.1.3 has 2.40.
const FTK: [f64; 12] = [
    1.78, 2.01, 2.20, 2.40, 2.51, 2.65, 2.74, 2.85, 2.93, 3.00, 3.05, 3.10,
];
const FCD: [f64; 12] = [
    11.5, 13.8, 16.1, 18.4, 20.5, 22.4, 24.4, 26.5, 28.5, 30.5, 32.4, 34.6,
];
const FTD: [f64; 12] = [
    1.23, 1.39, 1.52, 1.65, 1.74, 1.83, 1.89, 1.96, 2.02, 2.07, 2.10, 2.14,
];
const EC: [f64; 12] = [
    2.80e4, 3.00e4, 3.15e4, 3.25e4, 3.35e4, 3.45e4, 3.55e4, 3.60e4, 3.65e4, 3.70e4, 3.75e4, 3.80e4,
];

fn interp(table: &[f64; 12], fcu: f64) -> f64 {
    let g = &CONCRETE_GRADES;
    if fcu <= g[0] {
        return table[0];
    }
    if fcu >= g[11] {
        return table[11];
    }
    let k = g.partition_point(|x| *x <= fcu).clamp(1, 11);
    let w = (fcu - g[k - 1]) / (g[k] - g[k - 1]);
    table[k - 1] + w * (table[k] - table[k - 1])
}

/// Concrete design values of one strength class (MPa).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConcreteDesign {
    pub fcu_k: f64,
    pub fck: f64,
    pub ftk: f64,
    pub fcd: f64,
    pub ftd: f64,
    pub ec: f64,
}

impl ConcreteDesign {
    /// Table values; between classes linear interpolation (outside the
    /// table: the end class).
    pub fn jtg3362(fcu_k: f64) -> Self {
        Self {
            fcu_k,
            fck: interp(&FCK, fcu_k),
            ftk: interp(&FTK, fcu_k),
            fcd: interp(&FCD, fcu_k),
            ftd: interp(&FTD, fcu_k),
            ec: interp(&EC, fcu_k),
        }
    }

    /// Is `fcu_k` one of the table classes?
    pub fn is_table_grade(fcu_k: f64) -> bool {
        CONCRETE_GRADES.iter().any(|g| (g - fcu_k).abs() < 1e-9)
    }

    /// Characteristic values at a cube strength `fcu` during construction
    /// (§7.2.8: f'ck, f'tk "interpolated from Table 3.1.3" by f'cu).
    pub fn construction(fcu: f64) -> (f64, f64) {
        (interp(&FCK, fcu), interp(&FTK, fcu))
    }
}

/// Ordinary reinforcement grades (Table 3.2.3-1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RebarGrade {
    Hpb300,
    #[default]
    Hrb400,
    Hrb500,
}

impl RebarGrade {
    pub const ALL: [RebarGrade; 3] = [RebarGrade::Hpb300, RebarGrade::Hrb400, RebarGrade::Hrb500];

    pub const fn label(self) -> &'static str {
        match self {
            RebarGrade::Hpb300 => "HPB300",
            RebarGrade::Hrb400 => "HRB400 / HRBF400 / RRB400",
            RebarGrade::Hrb500 => "HRB500",
        }
    }
    /// fsk (MPa).
    pub const fn fsk(self) -> f64 {
        match self {
            RebarGrade::Hpb300 => 300.0,
            RebarGrade::Hrb400 => 400.0,
            RebarGrade::Hrb500 => 500.0,
        }
    }
    /// fsd (MPa).
    pub const fn fsd(self) -> f64 {
        match self {
            RebarGrade::Hpb300 => 250.0,
            RebarGrade::Hrb400 => 330.0,
            RebarGrade::Hrb500 => 415.0,
        }
    }
    /// f'sd (MPa).
    pub const fn fsd_c(self) -> f64 {
        match self {
            RebarGrade::Hpb300 => 250.0,
            RebarGrade::Hrb400 => 330.0,
            RebarGrade::Hrb500 => 400.0,
        }
    }
    /// fsd for stirrups (Table 3.2.3-1 note 1: ≤ 330 MPa).
    pub fn fsv(self) -> f64 {
        self.fsd().min(330.0)
    }
    /// Es (MPa).
    pub const fn es(self) -> f64 {
        match self {
            RebarGrade::Hpb300 => 2.1e5,
            _ => 2.0e5,
        }
    }
    /// ξb (Table 5.2.1).
    pub fn xi_b(self, fcu: f64) -> f64 {
        let band = xi_band(fcu);
        let row = match self {
            RebarGrade::Hpb300 => [0.58, 0.56, 0.54, 0.54],
            RebarGrade::Hrb400 => [0.53, 0.51, 0.49, 0.49],
            RebarGrade::Hrb500 => [0.49, 0.47, 0.46, 0.46],
        };
        row[band]
    }
}

/// Prestressing steel kinds (Table 3.2.3-2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TendonSteel {
    #[default]
    Strand,
    Wire,
    ThreadedBar,
}

impl TendonSteel {
    pub const ALL: [TendonSteel; 3] = [
        TendonSteel::Strand,
        TendonSteel::Wire,
        TendonSteel::ThreadedBar,
    ];

    pub const fn label(self) -> &'static str {
        match self {
            TendonSteel::Strand => "Strand 1×7",
            TendonSteel::Wire => "Stress-relieved wire",
            TendonSteel::ThreadedBar => "Threaded bar",
        }
    }
    /// fpd for a table fpk (MPa); `None` for a non-table fpk.
    pub fn fpd(self, fpk: f64) -> Option<f64> {
        let rows: &[(f64, f64)] = match self {
            TendonSteel::Strand => &[(1720.0, 1170.0), (1860.0, 1260.0), (1960.0, 1330.0)],
            TendonSteel::Wire => &[
                (1470.0, 1000.0),
                (1570.0, 1070.0),
                (1770.0, 1200.0),
                (1860.0, 1260.0),
            ],
            TendonSteel::ThreadedBar => &[(785.0, 650.0), (930.0, 770.0), (1080.0, 900.0)],
        };
        rows.iter()
            .find(|(k, _)| (k - fpk).abs() < 1e-6)
            .map(|r| r.1)
    }
    /// f'pd (MPa).
    pub const fn fpd_c(self) -> f64 {
        match self {
            TendonSteel::Strand => 390.0,
            TendonSteel::Wire => 410.0,
            TendonSteel::ThreadedBar => 400.0,
        }
    }
    /// Ep (MPa).
    pub const fn ep(self) -> f64 {
        match self {
            TendonSteel::Strand => 1.95e5,
            TendonSteel::Wire => 2.05e5,
            TendonSteel::ThreadedBar => 2.0e5,
        }
    }
    /// ξb (Table 5.2.1).
    pub fn xi_b(self, fcu: f64) -> f64 {
        [0.40, 0.38, 0.36, 0.35][xi_band(fcu)]
    }
}

fn xi_band(fcu: f64) -> usize {
    if fcu <= 50.0 + 1e-9 {
        0
    } else if fcu <= 60.0 + 1e-9 {
        1
    } else if fcu <= 70.0 + 1e-9 {
        2
    } else {
        3
    }
}

/// β of Table 5.1.4 (C50 and below 0.80 … C80 0.74; interpolated between).
pub fn beta_block(fcu: f64) -> f64 {
    if fcu <= 50.0 {
        0.80
    } else {
        (0.80 - (fcu.min(80.0) - 50.0) * 0.002).max(0.74)
    }
}

/// εcu (§5.1.5): 0.0033 up to C50, 0.003 at C80, linear between.
pub fn eps_cu(fcu: f64) -> f64 {
    if fcu <= 50.0 {
        0.0033
    } else {
        0.0033 - 0.0003 * (fcu.min(80.0) - 50.0) / 30.0
    }
}

/// ηθ (§6.5.3): 1.60 below C40, 1.45 (C40) … 1.35 (C80) linear.
pub fn eta_theta(fcu: f64) -> f64 {
    if fcu < 40.0 {
        1.60
    } else {
        1.45 - 0.10 * (fcu.min(80.0) - 40.0) / 40.0
    }
}

/// εcu, β at the design value the user may override.
pub fn block_params(fcu: f64) -> (f64, f64) {
    (beta_block(fcu), eps_cu(fcu))
}

// ── Coefficients ────────────────────────────────────────────────────────

/// Every code coefficient of the checks (code defaults).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DesignCoefficients {
    /// γ0 (§5.1.2).
    pub gamma0: f64,
    /// Load factor on the secondary prestress effects in the ULS (JTG D60).
    pub gamma_p2: f64,
    // §5.2.9 shear.
    pub alpha1_simple: f64,
    pub alpha1_continuous: f64,
    pub alpha2_psc: f64,
    pub alpha3_flanged: f64,
    pub vcs_coef: f64,
    pub vcs_p_factor: f64,
    pub vcs_rho_pv_factor: f64,
    pub p_max: f64,
    pub vsb_coef: f64,
    pub upper_coef: f64,
    pub lower_coef: f64,
    pub lower_slab_factor: f64,
    // §6.3.1 crack resistance.
    pub full_precast: f64,
    pub full_cip: f64,
    pub type_a_ftk: f64,
    pub tp_full_precast: f64,
    pub tp_full_cip: f64,
    pub tp_ab_precast: f64,
    pub tp_ab_cip: f64,
    // §6.4 crack width.
    pub c1_deformed: f64,
    pub c1_plain: f64,
    pub c2_coef: f64,
    pub c3_flexure: f64,
    pub c3_slab: f64,
    pub cover_max: f64,
    pub rho_te_min: f64,
    pub z_coef: f64,
    // §6.5 deflection.
    pub b0_factor: f64,
    pub camber_factor: f64,
    pub span_limit: f64,
    pub cantilever_limit: f64,
    pub rc_no_precamber: f64,
    // §7.1.5 / §7.1.6 service stresses.
    pub conc_service: f64,
    pub tendon_strand_service: f64,
    pub tendon_external_service: f64,
    pub tendon_bar_service: f64,
    pub principal_comp: f64,
    pub stirrup_tp_ftk: f64,
    // §7.2.8 construction.
    pub cs_comp: f64,
    pub cs_comp_rc: f64,
    pub cs_tens_low: f64,
    pub cs_tens_high: f64,
    pub cs_rho_low: f64,
    pub cs_rho_high: f64,
    pub cs_rebar: f64,
    // §5.5 torsion (partial, secondary sources).
    pub torsion_conc: f64,
    pub torsion_steel: f64,
    pub torsion_prestress: f64,
    pub torsion_zeta_min: f64,
    pub torsion_zeta_max: f64,
    pub torsion_section: f64,
    pub beta_t_num: f64,
    pub beta_t_den: f64,
    pub torsion_stirrup_min: f64,
    pub torsion_long_min: f64,
    // §5.3 eccentric compression / tension (partial).
    pub eta_den: f64,
    pub eta_zeta1_coef: f64,
    pub eta_zeta2_base: f64,
    pub eta_zeta2_slope: f64,
    pub phi_coef: f64,
    pub phi_exp: f64,
    pub phi_lambda_ref: f64,
    pub biaxial_alpha: f64,
    pub axial_threshold: f64,
}

impl Default for DesignCoefficients {
    fn default() -> Self {
        Self {
            gamma0: 1.0,
            gamma_p2: 1.0,
            alpha1_simple: 1.0,
            alpha1_continuous: 0.9,
            alpha2_psc: 1.25,
            alpha3_flanged: 1.1,
            vcs_coef: 0.45e-3,
            vcs_p_factor: 0.6,
            vcs_rho_pv_factor: 0.6,
            p_max: 2.5,
            vsb_coef: 0.75e-3,
            upper_coef: 0.51e-3,
            lower_coef: 0.50e-3,
            lower_slab_factor: 1.25,
            full_precast: 0.85,
            full_cip: 0.80,
            type_a_ftk: 0.70,
            tp_full_precast: 0.6,
            tp_full_cip: 0.4,
            tp_ab_precast: 0.7,
            tp_ab_cip: 0.5,
            c1_deformed: 1.0,
            c1_plain: 1.4,
            c2_coef: 0.5,
            c3_flexure: 1.0,
            c3_slab: 1.15,
            cover_max: 50.0,
            rho_te_min: 0.01,
            z_coef: 0.87,
            b0_factor: 0.95,
            camber_factor: 2.0,
            span_limit: 600.0,
            cantilever_limit: 300.0,
            rc_no_precamber: 1600.0,
            conc_service: 0.5,
            tendon_strand_service: 0.65,
            tendon_external_service: 0.60,
            tendon_bar_service: 0.75,
            principal_comp: 0.6,
            stirrup_tp_ftk: 0.5,
            cs_comp: 0.70,
            cs_comp_rc: 0.80,
            cs_tens_low: 0.70,
            cs_tens_high: 1.15,
            cs_rho_low: 0.002,
            cs_rho_high: 0.004,
            cs_rebar: 0.75,
            torsion_conc: 0.35,
            torsion_steel: 1.2,
            torsion_prestress: 0.05,
            torsion_zeta_min: 0.6,
            torsion_zeta_max: 1.7,
            torsion_section: 0.51,
            beta_t_num: 1.5,
            beta_t_den: 0.5,
            torsion_stirrup_min: 0.24,
            torsion_long_min: 0.6,
            eta_den: 1400.0,
            eta_zeta1_coef: 0.5,
            eta_zeta2_base: 1.15,
            eta_zeta2_slope: 0.01,
            phi_coef: 0.004,
            phi_exp: 1.8,
            phi_lambda_ref: 8.0,
            biaxial_alpha: 1.5,
            axial_threshold: 0.02,
        }
    }
}

impl DesignCoefficients {
    /// Provenance of every field (same order as the struct).
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Self::default();
        let v = VerificationStatus::Verified;
        let p = |key, label, unit, default, status, source| ParamInfo {
            key,
            label,
            unit,
            default,
            status,
            source,
        };
        vec![
            p(
                "gamma0",
                "γ0 重要性系数（安全等级二级）",
                "",
                d.gamma0,
                v,
                SRC_512,
            ),
            p(
                "gamma_p2",
                "预加力次效应分项系数（承载能力）",
                "",
                d.gamma_p2,
                VerificationStatus::Unverified,
                SRC_D60,
            ),
            p(
                "alpha1_simple",
                "α1 简支 / 连续梁端支点",
                "",
                d.alpha1_simple,
                v,
                SRC_529,
            ),
            p(
                "alpha1_continuous",
                "α1 连续梁中间支点 / 悬臂",
                "",
                d.alpha1_continuous,
                v,
                SRC_529,
            ),
            p(
                "alpha2_psc",
                "α2 预应力混凝土",
                "",
                d.alpha2_psc,
                v,
                SRC_529,
            ),
            p(
                "alpha3_flanged",
                "α3 T/I 形（矩形 1.0）",
                "",
                d.alpha3_flanged,
                v,
                SRC_529,
            ),
            p(
                "vcs_coef",
                "Vcs 系数 0.45×10^-3",
                "",
                d.vcs_coef,
                v,
                SRC_529,
            ),
            p(
                "vcs_p_factor",
                "(2+0.6P) 中 0.6",
                "",
                d.vcs_p_factor,
                v,
                SRC_529,
            ),
            p(
                "vcs_rho_pv_factor",
                "0.6ρpv·fpv 中 0.6",
                "",
                d.vcs_rho_pv_factor,
                v,
                SRC_529,
            ),
            p("p_max", "P 上限 2.5", "", d.p_max, v, SRC_529),
            p(
                "vsb_coef",
                "Vsb / Vpb 系数 0.75×10^-3",
                "",
                d.vsb_coef,
                v,
                SRC_529,
            ),
            p(
                "upper_coef",
                "截面上限 0.51×10^-3√fcu,k·b·h0",
                "",
                d.upper_coef,
                v,
                SRC_5211,
            ),
            p(
                "lower_coef",
                "免算下限 0.50×10^-3α2·ftd·b·h0",
                "",
                d.lower_coef,
                v,
                SRC_5211,
            ),
            p(
                "lower_slab_factor",
                "板式受弯构件下限放大 1.25",
                "",
                d.lower_slab_factor,
                v,
                SRC_5211,
            ),
            p(
                "full_precast",
                "全预应力 预制 σst−0.85σpc≤0",
                "",
                d.full_precast,
                v,
                SRC_631,
            ),
            p(
                "full_cip",
                "全预应力 现浇/分段 σst−0.80σpc≤0",
                "",
                d.full_cip,
                v,
                SRC_631,
            ),
            p(
                "type_a_ftk",
                "A 类 σst−σpc≤0.7ftk",
                "",
                d.type_a_ftk,
                v,
                SRC_631,
            ),
            p(
                "tp_full_precast",
                "全预应力 预制 σtp≤0.6ftk",
                "",
                d.tp_full_precast,
                v,
                SRC_631,
            ),
            p(
                "tp_full_cip",
                "全预应力 现浇 σtp≤0.4ftk",
                "",
                d.tp_full_cip,
                v,
                SRC_631,
            ),
            p(
                "tp_ab_precast",
                "A/B 类 预制 σtp≤0.7ftk",
                "",
                d.tp_ab_precast,
                v,
                SRC_631,
            ),
            p(
                "tp_ab_cip",
                "A/B 类 现浇 σtp≤0.5ftk",
                "",
                d.tp_ab_cip,
                v,
                SRC_631,
            ),
            p("c1_deformed", "C1 带肋钢筋", "", d.c1_deformed, v, SRC_642),
            p("c1_plain", "C1 光圆钢筋", "", d.c1_plain, v, SRC_642),
            p(
                "c2_coef",
                "C2 = 1 + 0.5Ml/Ms 中 0.5",
                "",
                d.c2_coef,
                v,
                SRC_642,
            ),
            p("c3_flexure", "C3 受弯构件", "", d.c3_flexure, v, SRC_642),
            p(
                "c3_slab",
                "C3 钢筋混凝土板式受弯",
                "",
                d.c3_slab,
                v,
                SRC_642,
            ),
            p("cover_max", "c ≤ 50 mm", "mm", d.cover_max, v, SRC_642),
            p("rho_te_min", "ρte 下限 0.01", "", d.rho_te_min, v, SRC_642),
            p("z_coef", "z = 0.87h0（RC σss）", "", d.z_coef, v, SRC_642),
            p("b0_factor", "B0 = 0.95EcI0", "", d.b0_factor, v, SRC_652),
            p(
                "camber_factor",
                "预加力反拱长期系数 2.0",
                "",
                d.camber_factor,
                v,
                SRC_652,
            ),
            p("span_limit", "挠度限值 L/600", "", d.span_limit, v, SRC_652),
            p(
                "cantilever_limit",
                "悬臂端 L/300",
                "",
                d.cantilever_limit,
                v,
                SRC_652,
            ),
            p(
                "rc_no_precamber",
                "RC 免设预拱 L/1600",
                "",
                d.rc_no_precamber,
                v,
                SRC_652,
            ),
            p(
                "conc_service",
                "σkc+σpt ≤ 0.5fck",
                "",
                d.conc_service,
                v,
                SRC_715,
            ),
            p(
                "tendon_strand_service",
                "钢绞线/钢丝 σpe+σp ≤ 0.65fpk",
                "",
                d.tendon_strand_service,
                v,
                SRC_715,
            ),
            p(
                "tendon_external_service",
                "体外束 ≤ 0.60fpk",
                "",
                d.tendon_external_service,
                v,
                SRC_715,
            ),
            p(
                "tendon_bar_service",
                "螺纹钢筋 ≤ 0.75fpk",
                "",
                d.tendon_bar_service,
                v,
                SRC_715,
            ),
            p(
                "principal_comp",
                "σcp ≤ 0.6fck",
                "",
                d.principal_comp,
                v,
                SRC_715,
            ),
            p(
                "stirrup_tp_ftk",
                "σtp ≤ 0.5ftk 仅构造箍筋",
                "",
                d.stirrup_tp_ftk,
                v,
                SRC_715,
            ),
            p("cs_comp", "施工 σtcc ≤ 0.70f'ck", "", d.cs_comp, v, SRC_728),
            p(
                "cs_comp_rc",
                "RC 施工 σtcc ≤ 0.80f'ck",
                "",
                d.cs_comp_rc,
                v,
                SRC_728,
            ),
            p(
                "cs_tens_low",
                "施工 σtct ≤ 0.70f'tk（配筋率 0.2%）",
                "",
                d.cs_tens_low,
                v,
                SRC_728,
            ),
            p(
                "cs_tens_high",
                "施工 σtct ≤ 1.15f'tk（配筋率 0.4%）",
                "",
                d.cs_tens_high,
                v,
                SRC_728,
            ),
            p(
                "cs_rho_low",
                "施工拉应力区配筋率 0.2%",
                "",
                d.cs_rho_low,
                v,
                SRC_728,
            ),
            p(
                "cs_rho_high",
                "施工拉应力区配筋率 0.4%",
                "",
                d.cs_rho_high,
                v,
                SRC_728,
            ),
            p(
                "cs_rebar",
                "RC 施工 σsi ≤ 0.75fsk",
                "",
                d.cs_rebar,
                v,
                SRC_728,
            ),
            p(
                "torsion_conc",
                "抗扭混凝土项 k·βt·ftd·Wt",
                "",
                d.torsion_conc,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_steel",
                "抗扭箍筋项 k·√ζ·fsv·Ast1/s·Acor",
                "",
                d.torsion_steel,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_prestress",
                "抗扭预应力项 k·σpc·Wt",
                "",
                d.torsion_prestress,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_zeta_min",
                "ζ 下限",
                "",
                d.torsion_zeta_min,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_zeta_max",
                "ζ 上限",
                "",
                d.torsion_zeta_max,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_section",
                "剪扭截面限值 k·√fcu,k (MPa)",
                "",
                d.torsion_section,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "beta_t_num",
                "βt 分子",
                "",
                d.beta_t_num,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "beta_t_den",
                "βt 分母系数",
                "",
                d.beta_t_den,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_stirrup_min",
                "抗扭箍筋最小配筋率 k·ftd/fsv",
                "",
                d.torsion_stirrup_min,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "torsion_long_min",
                "抗扭纵筋最小配筋率 k·√(T/Vb)·ftd/fsd",
                "",
                d.torsion_long_min,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "eta_den",
                "偏压二阶 η 分母",
                "",
                d.eta_den,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "eta_zeta1_coef",
                "ζ1 = k·fcd·A/N ≤ 1",
                "",
                d.eta_zeta1_coef,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "eta_zeta2_base",
                "ζ2 = k − slope·l0/h ≤ 1",
                "",
                d.eta_zeta2_base,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "eta_zeta2_slope",
                "ζ2 斜率",
                "",
                d.eta_zeta2_slope,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "phi_coef",
                "轴压稳定 φ 拟合系数",
                "",
                d.phi_coef,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "phi_exp",
                "轴压稳定 φ 拟合指数",
                "",
                d.phi_exp,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "phi_lambda_ref",
                "轴压稳定 φ 长细比基准",
                "",
                d.phi_lambda_ref,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "biaxial_alpha",
                "双向偏压指数 α",
                "",
                d.biaxial_alpha,
                VerificationStatus::Partial,
                SRC_55,
            ),
            p(
                "axial_threshold",
                "偏压验算轴力阈值 k·fcd·A",
                "",
                d.axial_threshold,
                VerificationStatus::Partial,
                SRC_55,
            ),
        ]
    }
}

/// Provenance of the material tables (one row per table).
pub fn material_provenance() -> Vec<ParamInfo> {
    let v = VerificationStatus::Verified;
    vec![
        ParamInfo {
            key: "concrete",
            label: "fck/ftk/fcd/ftd/Ec C25…C80",
            unit: "MPa",
            default: 0.0,
            status: v,
            source: SRC_313,
        },
        ParamInfo {
            key: "steel",
            label: "fsk/fsd/f'sd, fpd/f'pd, Es/Ep",
            unit: "MPa",
            default: 0.0,
            status: v,
            source: SRC_323,
        },
        ParamInfo {
            key: "block",
            label: "β, εcu, ξb",
            unit: "",
            default: 0.0,
            status: v,
            source: SRC_514,
        },
        ParamInfo {
            key: "source",
            label: "JTG 3362-2018",
            unit: "",
            default: 0.0,
            status: v,
            source: SRC_EN,
        },
    ]
}

// ── Section geometry ────────────────────────────────────────────────────

/// A concrete section: outer loop + holes in mm, `y` up (depth axis).
#[derive(Debug, Clone, PartialEq)]
pub struct DesignSection {
    pub outer: Vec<[f64; 2]>,
    pub holes: Vec<Vec<[f64; 2]>>,
}

/// Gross properties of a [`DesignSection`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GrossProps {
    pub area: f64,
    /// Centroid height (mm, same axis as the polygon `y`).
    pub yc: f64,
    pub inertia: f64,
    pub y_top: f64,
    pub y_bot: f64,
    /// Static moment of the part above the centroid S0 (mm³).
    pub s0: f64,
    /// Total width at the centroid (sum of webs, mm).
    pub b_centroid: f64,
}

impl GrossProps {
    pub fn h(&self) -> f64 {
        self.y_top - self.y_bot
    }
    /// Top fibre distance from the centroid.
    pub fn yt(&self) -> f64 {
        self.y_top - self.yc
    }
    /// Bottom fibre distance from the centroid.
    pub fn yb(&self) -> f64 {
        self.yc - self.y_bot
    }
}

fn poly_area_moment(p: &[[f64; 2]]) -> (f64, f64, f64) {
    // (A, Sx = ∫y dA, Ixx0 = ∫y² dA), unsigned orientation handled by caller.
    let n = p.len();
    let (mut a, mut sy, mut iy) = (0.0, 0.0, 0.0);
    for k in 0..n {
        let [x0, y0] = p[k];
        let [x1, y1] = p[(k + 1) % n];
        let c = x0 * y1 - x1 * y0;
        a += c;
        sy += (y0 + y1) * c;
        iy += (y0 * y0 + y0 * y1 + y1 * y1) * c;
    }
    (a / 2.0, sy / 6.0, iy / 12.0)
}

fn signed(p: &[[f64; 2]]) -> (f64, f64, f64) {
    let (a, s, i) = poly_area_moment(p);
    if a < 0.0 { (-a, -s, -i) } else { (a, s, i) }
}

/// Clip a polygon to `y ≥ y0` (`above`) or `y ≤ y0`.
fn clip(p: &[[f64; 2]], y0: f64, above: bool) -> Vec<[f64; 2]> {
    let inside = |q: &[f64; 2]| if above { q[1] >= y0 } else { q[1] <= y0 };
    let mut out = Vec::with_capacity(p.len() + 2);
    let n = p.len();
    for k in 0..n {
        let a = p[k];
        let b = p[(k + 1) % n];
        let (ia, ib) = (inside(&a), inside(&b));
        if ia {
            out.push(a);
        }
        if ia != ib {
            let t = (y0 - a[1]) / (b[1] - a[1]);
            out.push([a[0] + t * (b[0] - a[0]), y0]);
        }
    }
    out
}

impl DesignSection {
    /// Rectangle `b × h`, bottom at y = 0.
    pub fn rectangle(b: f64, h: f64) -> Self {
        Self {
            outer: vec![[0.0, 0.0], [b, 0.0], [b, h], [0.0, h]],
            holes: Vec::new(),
        }
    }

    /// T section: web `b × h`, top flange `bf × hf`.
    pub fn tee(b: f64, h: f64, bf: f64, hf: f64) -> Self {
        let (x0, x1) = ((bf - b) / 2.0, (bf + b) / 2.0);
        Self {
            outer: vec![
                [x0, 0.0],
                [x1, 0.0],
                [x1, h - hf],
                [bf, h - hf],
                [bf, h],
                [0.0, h],
                [0.0, h - hf],
                [x0, h - hf],
            ],
            holes: Vec::new(),
        }
    }

    /// Mirror about the horizontal axis (hogging moments).
    pub fn flipped(&self) -> Self {
        let f = |l: &Vec<[f64; 2]>| l.iter().map(|q| [q[0], -q[1]]).collect::<Vec<_>>();
        Self {
            outer: f(&self.outer),
            holes: self.holes.iter().map(f).collect(),
        }
    }

    fn loops(&self) -> impl Iterator<Item = (&Vec<[f64; 2]>, f64)> {
        std::iter::once((&self.outer, 1.0)).chain(self.holes.iter().map(|h| (h, -1.0)))
    }

    fn bounds(&self) -> (f64, f64) {
        let ys = self.outer.iter().map(|q| q[1]);
        let lo = ys.clone().fold(f64::INFINITY, f64::min);
        let hi = ys.fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
    }

    /// `(A, ∫y dA, ∫y² dA)` of the part with `y ≥ y0` (or ≤).
    fn part(&self, y0: f64, above: bool) -> (f64, f64, f64) {
        let mut t = (0.0, 0.0, 0.0);
        for (l, s) in self.loops() {
            let c = clip(l, y0, above);
            if c.len() < 3 {
                continue;
            }
            let (a, sy, iy) = signed(&c);
            t.0 += s * a;
            t.1 += s * sy;
            t.2 += s * iy;
        }
        t
    }

    /// Total chord width at height `y` (sum over loops).
    pub fn width_at(&self, y: f64) -> f64 {
        let eps = 1e-6 * (self.bounds().1 - self.bounds().0).max(1.0);
        let (a1, _, _) = self.part(y - eps, true);
        let (a2, _, _) = self.part(y + eps, true);
        (a1 - a2) / (2.0 * eps)
    }

    /// Gross properties.
    pub fn gross(&self) -> GrossProps {
        let (lo, hi) = self.bounds();
        let (a, sy, iy) = self.part(lo - 1.0, true);
        let yc = sy / a;
        let inertia = iy - a * yc * yc;
        let (a_up, s_up, _) = self.part(yc, true);
        let s0 = s_up - a_up * yc;
        GrossProps {
            area: a,
            yc,
            inertia,
            y_top: hi,
            y_bot: lo,
            s0,
            b_centroid: self.width_at(yc),
        }
    }

    /// Static moment about the centroid of the part above `y` (mm³).
    pub fn static_moment_above(&self, y: f64, yc: f64) -> f64 {
        let (a, s, _) = self.part(y, true);
        s - a * yc
    }

    /// Compression block of depth `x` from the top: `(area, distance of its
    /// centroid from the top fibre)`.
    pub fn block(&self, x: f64) -> (f64, f64) {
        let (_, hi) = self.bounds();
        let (a, s, _) = self.part(hi - x, true);
        if a <= 0.0 {
            return (0.0, 0.0);
        }
        (a, hi - s / a)
    }

    /// Notional thickness `h = 2A/u` (mm): `u` = outer perimeter + inner
    /// perimeter × `inner_factor` (JTG 3362 Annex C: "u is the perimeter of
    /// the member in contact with the atmosphere").
    pub fn notional_thickness(&self, inner_factor: f64) -> f64 {
        let per = |l: &Vec<[f64; 2]>| {
            (0..l.len())
                .map(|k| {
                    let (a, b) = (l[k], l[(k + 1) % l.len()]);
                    (b[0] - a[0]).hypot(b[1] - a[1])
                })
                .sum::<f64>()
        };
        let u = per(&self.outer) + inner_factor * self.holes.iter().map(per).sum::<f64>();
        2.0 * self.gross().area / u
    }
}

// ── Reinforcement of a section (one bending direction) ─────────────────

/// Steel of one section, measured from the **compression (top) edge
/// and tension (bottom) edge** of the section as designed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SectionSteel {
    /// Tension-zone ordinary steel As (mm²) and its centroid from the
    /// tension edge as (mm).
    pub as_t: f64,
    pub a_s: f64,
    /// Compression-zone ordinary steel A's, a's.
    pub as_c: f64,
    pub a_s_c: f64,
    /// Tension-zone prestressing steel Ap, ap (from tension edge).
    pub ap_t: f64,
    pub a_p: f64,
    /// Compression-zone prestressing steel A'p, a'p and σ'p0 (MPa).
    pub ap_c: f64,
    pub a_p_c: f64,
    pub sigma_p0_c: f64,
    pub rebar: RebarGrade,
    pub tendon: TendonSteel,
    /// fpd, f'pd (MPa) — from the table for the tendon fpk, or user.
    pub fpd: f64,
    pub fpd_c: f64,
}

/// Flexural capacity result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlexureResult {
    /// Depth of the rectangular block x (mm).
    pub x: f64,
    pub h0: f64,
    pub xi_b: f64,
    /// Capacity Mu (N·mm) — Eq. 5.2.2-1 / 5.2.3-2 or 5.2.4.
    pub mu: f64,
    /// x ≤ ξb·h0 satisfied.
    pub x_ok: bool,
    /// Eq. 5.2.4 used (x < 2a').
    pub small_x: bool,
    /// Block reaches into the web (T / box: Eq. 5.2.3-2 regime).
    pub web_in_compression: bool,
}

/// Normal-section flexural capacity (§5.2.2 – §5.2.4) of a polygon
/// section; `fcd` design compressive strength, `fcu` the class (for ξb).
pub fn flexural_capacity(
    sec: &DesignSection,
    st: &SectionSteel,
    fcd: f64,
    fcu: f64,
) -> FlexureResult {
    let g = sec.gross();
    let h = g.h();
    let ft = st.rebar.fsd() * st.as_t + st.fpd * st.ap_t;
    let a = if ft > 0.0 {
        (st.rebar.fsd() * st.as_t * st.a_s + st.fpd * st.ap_t * st.a_p) / ft
    } else {
        st.a_s.max(st.a_p)
    };
    let h0 = h - a;
    let comp_p = (st.fpd_c - st.sigma_p0_c) * st.ap_c;
    let fc_s = st.rebar.fsd_c() * st.as_c;
    let need = ft - fc_s - comp_p; // fcd·Ac(x) must equal this
    let mut xi_b = 1.0f64;
    if st.as_t > 0.0 {
        xi_b = xi_b.min(st.rebar.xi_b(fcu));
    }
    if st.ap_t > 0.0 {
        xi_b = xi_b.min(st.tendon.xi_b(fcu));
    }
    // Solve fcd·Ac(x) = need by bisection.
    let (mut lo, mut hi) = (0.0, h);
    let x = if need <= 0.0 {
        0.0
    } else if fcd * sec.block(h).0 <= need {
        h
    } else {
        for _ in 0..100 {
            let mid = 0.5 * (lo + hi);
            if fcd * sec.block(mid).0 < need {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    };
    // Flange depth: does the block reach a narrower part?
    let top_w = sec.width_at(g.y_top - 1e-3 * h);
    let web_in = x > 0.0 && sec.width_at(g.y_top - 0.999 * x) < 0.999 * top_w;
    let has_comp = st.as_c > 0.0 || st.ap_c > 0.0;
    let a_c = {
        let f = fc_s + comp_p.abs();
        if f > 0.0 {
            (fc_s * st.a_s_c + comp_p.abs() * st.a_p_c) / f
        } else {
            0.0
        }
    };
    let x_min = if comp_p > 0.0 {
        2.0 * a_c
    } else {
        2.0 * st.a_s_c
    };
    let small_x = has_comp && x < x_min;
    let mu = if small_x {
        if comp_p > 0.0 {
            st.fpd * st.ap_t * (h - st.a_p - a_c) + st.rebar.fsd() * st.as_t * (h - st.a_s - a_c)
        } else {
            st.fpd * st.ap_t * (h - st.a_p - st.a_s_c)
                + st.rebar.fsd() * st.as_t * (h - st.a_s - st.a_s_c)
                - comp_p * (st.a_p_c - st.a_s_c)
        }
    } else {
        let (ac, dc) = sec.block(x);
        fcd * ac * (h0 - dc) + fc_s * (h0 - st.a_s_c) + comp_p * (h0 - st.a_p_c)
    };
    let res = FlexureResult {
        x,
        h0,
        xi_b,
        mu,
        x_ok: x <= xi_b * h0 + 1e-9,
        small_x,
        web_in_compression: web_in,
    };
    if small_x {
        // The compression steel need not be taken into account (§5.2.4
        // applies "when [it] is taken into account"): use the larger of
        // Eq. 5.2.4 and Eq. 5.2.2/5.2.3 without it.
        let plain = SectionSteel {
            as_c: 0.0,
            ap_c: 0.0,
            ..*st
        };
        let r2 = flexural_capacity(sec, &plain, fcd, fcu);
        if r2.mu > res.mu && r2.x_ok {
            return FlexureResult {
                small_x: false,
                ..r2
            };
        }
    }
    res
}

// ── Shear (§5.2.9 – §5.2.12) ───────────────────────────────────────────

/// Shear inputs (N, mm, MPa).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShearInput {
    /// Web width b (mm, sum of webs) and effective depth h0 at the section.
    pub b: f64,
    pub h0: f64,
    pub fcu_k: f64,
    pub ftd: f64,
    /// α1, α2, α3.
    pub alpha1: f64,
    pub alpha2: f64,
    pub alpha3: f64,
    /// Longitudinal tension steel (Ap + As) for P = 100ρ.
    pub a_long: f64,
    /// Stirrups Asv (mm², all legs) at spacing sv (mm), fsv (MPa).
    pub asv: f64,
    pub sv: f64,
    pub fsv: f64,
    /// Vertical prestressing bars Apv at spacing sp, fpv.
    pub apv: f64,
    pub sp: f64,
    pub fpv: f64,
    /// Bent prestressing steel: Σ Apb·sinθp (mm²) with fpd.
    pub apb_sin: f64,
    pub fpd: f64,
    /// Bent ordinary bars: Σ Asb·sinθs with fsd.
    pub asb_sin: f64,
    pub fsd: f64,
    /// Slab-type member without stirrups (×1.25 on the lower limit).
    pub slab: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShearResult {
    pub p: f64,
    pub rho_sv: f64,
    /// Vcs, Vsb, Vpb, Vu (N).
    pub vcs: f64,
    pub vsb: f64,
    pub vpb: f64,
    pub vu: f64,
    /// Upper limit (Eq. 5.2.11, N) and lower "no check" limit (5.2.12).
    pub v_upper: f64,
    pub v_lower: f64,
}

pub fn shear_capacity(s: &ShearInput, c: &DesignCoefficients) -> ShearResult {
    let bh0 = s.b * s.h0;
    let p = (100.0 * s.a_long / bh0).min(c.p_max);
    let rho_sv = if s.sv > 0.0 {
        s.asv / (s.sv * s.b)
    } else {
        0.0
    };
    let rho_pv = if s.sp > 0.0 {
        s.apv / (s.sp * s.b)
    } else {
        0.0
    };
    let inner = (2.0 + c.vcs_p_factor * p)
        * s.fcu_k.sqrt()
        * (rho_sv * s.fsv + c.vcs_rho_pv_factor * rho_pv * s.fpv);
    let vcs = c.vcs_coef * s.alpha1 * s.alpha2 * s.alpha3 * bh0 * inner.max(0.0).sqrt() * 1e3;
    let vsb = c.vsb_coef * s.fsd * s.asb_sin * 1e3;
    let vpb = c.vsb_coef * s.fpd * s.apb_sin * 1e3;
    let v_upper = c.upper_coef * s.fcu_k.sqrt() * bh0 * 1e3;
    let v_lower = c.lower_coef
        * s.alpha2
        * s.ftd
        * bh0
        * 1e3
        * if s.slab { c.lower_slab_factor } else { 1.0 };
    ShearResult {
        p,
        rho_sv,
        vcs,
        vsb,
        vpb,
        vu: vcs + vsb + vpb,
        v_upper,
        v_lower,
    }
}

// ── Serviceability (§6.3) ──────────────────────────────────────────────

/// Member classes of §6.1.2 (+ RC).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MemberClass {
    #[default]
    Full,
    TypeA,
    TypeB,
    Rc,
}

impl MemberClass {
    pub const ALL: [MemberClass; 4] = [
        MemberClass::Full,
        MemberClass::TypeA,
        MemberClass::TypeB,
        MemberClass::Rc,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            MemberClass::Full => "Full prestress",
            MemberClass::TypeA => "Partial prestress Type A",
            MemberClass::TypeB => "Partial prestress Type B",
            MemberClass::Rc => "Reinforced concrete",
        }
    }
}

/// One check: `demand ≤ capacity`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Check {
    pub demand: f64,
    pub capacity: f64,
}

impl Check {
    pub fn ok(&self) -> bool {
        self.demand <= self.capacity + 1e-9 * self.capacity.abs().max(1.0)
    }
    /// demand / capacity (`∞` for capacity ≤ 0 with positive demand).
    pub fn ratio(&self) -> f64 {
        if self.capacity.abs() < 1e-12 {
            if self.demand <= 1e-12 {
                0.0
            } else {
                f64::INFINITY
            }
        } else {
            self.demand / self.capacity
        }
    }
}

/// Normal-section crack resistance §6.3.1, written as `demand ≤ capacity`
/// (stresses at the tension edge in MPa: σst, σlt tension positive from
/// Ms / Ml, σpc pre-compression positive):
/// * full PSC: σst ≤ 0.85σpc (precast) / 0.80σpc (cast-in-place);
/// * Type A: σst ≤ σpc + 0.7ftk and σlt ≤ σpc;
/// * Type B: no decompression under self weight — pass σst = σ(self
///   weight): σst ≤ σpc;
/// * RC: none.
pub fn normal_crack(
    class: MemberClass,
    precast: bool,
    sigma_st: f64,
    sigma_lt: f64,
    sigma_pc: f64,
    ftk: f64,
    c: &DesignCoefficients,
) -> (Option<Check>, Option<Check>) {
    match class {
        MemberClass::Full => {
            let k = if precast { c.full_precast } else { c.full_cip };
            (
                Some(Check {
                    demand: sigma_st,
                    capacity: k * sigma_pc,
                }),
                None,
            )
        }
        MemberClass::TypeA => (
            Some(Check {
                demand: sigma_st,
                capacity: sigma_pc + c.type_a_ftk * ftk,
            }),
            Some(Check {
                demand: sigma_lt,
                capacity: sigma_pc,
            }),
        ),
        MemberClass::TypeB => (
            Some(Check {
                demand: sigma_st,
                capacity: sigma_pc,
            }),
            None,
        ),
        MemberClass::Rc => (None, None),
    }
}

/// Principal stresses (§6.3.3, compression positive): `(σtp, σcp)` with
/// σtp the principal tensile stress as a positive number when tensile.
pub fn principal(sigma_cx: f64, sigma_cy: f64, tau: f64) -> (f64, f64) {
    let m = (sigma_cx + sigma_cy) / 2.0;
    let r = (((sigma_cx - sigma_cy) / 2.0).powi(2) + tau * tau).sqrt();
    // σtp = m − r (≤ 0 is tension in the code's sign); report tension +.
    (-(m - r), m + r)
}

/// Principal tensile stress limit (§6.3.1-2).
pub fn tp_limit(class: MemberClass, precast: bool, ftk: f64, c: &DesignCoefficients) -> f64 {
    ftk * match (class, precast) {
        (MemberClass::Full, true) => c.tp_full_precast,
        (MemberClass::Full, false) => c.tp_full_cip,
        (_, true) => c.tp_ab_precast,
        (_, false) => c.tp_ab_cip,
    }
}

// ── Crack width (§6.4) ─────────────────────────────────────────────────

/// Crack width limit (Table 6.4.2) for environment class 1..=7 (I…VII):
/// `(RC / Type B with threaded bars, Type B with strands / wires)` in mm;
/// `None` = cracking not permitted.
pub fn crack_limit(env: u8) -> (f64, Option<f64>) {
    match env {
        1 | 2 | 7 => (0.20, Some(0.10)),
        3 | 4 | 6 => (0.15, Some(0.10)),
        _ => (0.10, None),
    }
}

/// Crack width inputs (§6.4.3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrackInput {
    pub c1: f64,
    pub c3: f64,
    /// Ml / Ms for C2.
    pub ml_over_ms: f64,
    /// Steel stress σss (MPa) and modulus Es.
    pub sigma_ss: f64,
    pub es: f64,
    /// Cover c (mm, capped at `cover_max`) and equivalent diameter d (mm).
    pub cover: f64,
    pub d: f64,
    pub rho_te: f64,
}

/// Wcr (mm) — Eq. 6.4.3.
pub fn crack_width(i: &CrackInput, c: &DesignCoefficients) -> f64 {
    let c2 = 1.0 + c.c2_coef * i.ml_over_ms.max(0.0);
    let rho = i.rho_te.clamp(c.rho_te_min, 1.0);
    let cover = i.cover.min(c.cover_max);
    (i.c1 * c2 * i.c3 * i.sigma_ss.max(0.0) / i.es * (cover + i.d) / (0.36 + 1.7 * rho)).max(0.0)
}

/// RC flexure σss = Ms / (0.87·As·h0) (Eq. 6.4.4-2).
pub fn sigma_ss_rc(ms: f64, as_t: f64, h0: f64, c: &DesignCoefficients) -> f64 {
    ms / (c.z_coef * as_t * h0)
}

/// Type B σss (Eq. 6.4.4-3..6): `ms_total = Ms ± Mp2`, `np0` (N), `ep`
/// distance of Np0 from the centroid of (Ap + As) (mm), `gamma_f` = γ'f.
pub fn sigma_ss_type_b(
    ms_total: f64,
    np0: f64,
    ep: f64,
    a_steel: f64,
    h0: f64,
    gamma_f: f64,
) -> f64 {
    if np0 <= 0.0 {
        return ms_total / (0.87 * a_steel * h0);
    }
    let e = ep + ms_total / np0;
    let z = ((0.87 - 0.12 * (1.0 - gamma_f) * (h0 / e).powi(2)) * h0).max(0.1 * h0);
    (ms_total - np0 * (z - ep)) / (a_steel * z)
}

// ── Stiffness / deflection (§6.5) ──────────────────────────────────────

/// Cracked transformed section (concrete in compression + n·steel) for a
/// sagging moment: `(neutral axis depth from top, Icr)`; `layers` =
/// `(area mm², depth from top mm, n = Es/Ec)`.
pub fn cracked_section(sec: &DesignSection, layers: &[(f64, f64, f64)]) -> (f64, f64) {
    let g = sec.gross();
    let h = g.h();
    let fm = |xn: f64| -> f64 {
        let (a, d) = sec.block(xn);
        let conc = a * (xn - d);
        let st: f64 = layers.iter().map(|(a, dd, n)| n * a * (xn - dd)).sum();
        conc + st
    };
    let (mut lo, mut hi) = (1e-6 * h, h);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if fm(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let xn = 0.5 * (lo + hi);
    // I of the compression block about the neutral axis.
    let y_na = g.y_top - xn;
    let (a, s, i) = sec.part(y_na, true);
    let ic = i - 2.0 * y_na * s + y_na * y_na * a;
    let isteel: f64 = layers
        .iter()
        .map(|(a, d, n)| n * a * (d - xn).powi(2))
        .sum();
    (xn, ic + isteel)
}

/// RC effective stiffness B (Eq. 6.5.2-1/2).
pub fn stiffness_rc(b0: f64, bcr: f64, mcr: f64, ms: f64) -> f64 {
    if ms.abs() < mcr || ms.abs() < 1e-9 {
        return b0;
    }
    let r = (mcr / ms.abs()).powi(2);
    b0 / (r + (1.0 - r) * b0 / bcr)
}

/// Type B: deflection-equivalent stiffness for a moment Ms with B0 up to
/// Mcr and Bcr beyond (Eq. 6.5.2-5/6): Ms / (Mcr/B0 + (Ms − Mcr)/Bcr).
pub fn stiffness_type_b(b0: f64, bcr: f64, mcr: f64, ms: f64) -> f64 {
    let ms = ms.abs();
    if ms <= mcr || ms < 1e-9 {
        return b0;
    }
    ms / (mcr / b0 + (ms - mcr) / bcr)
}

/// Pre-camber (§6.5.5) of a PSC member: `long_defl − long_camber` when
/// positive (else 0 — not needed).
pub fn precamber_psc(long_defl: f64, long_camber: f64) -> f64 {
    (long_defl - long_camber).max(0.0)
}

/// Construction tension limit σtct (§7.2.8) for a tension-zone
/// reinforcement ratio ρ: 0 below 0.2 % (no tension permitted), 0.70f'tk
/// at 0.2 %, 1.15f'tk at 0.4 % and above (linear between; 1.15f'tk is the
/// absolute cap).
pub fn construction_tension_limit(rho: f64, ftk_c: f64, c: &DesignCoefficients) -> f64 {
    if rho + 1e-12 < c.cs_rho_low {
        return 0.0;
    }
    let w = ((rho - c.cs_rho_low) / (c.cs_rho_high - c.cs_rho_low)).clamp(0.0, 1.0);
    ftk_c * (c.cs_tens_low + w * (c.cs_tens_high - c.cs_tens_low))
}

/// Required tension-zone reinforcement ratio ρ for a construction-stage
/// tensile stress σtct (§7.2.8, MPa, tension +): `Some(0)` for σtct ≤ 0,
/// ρlow (0.2 %) up to 0.70f'tk, linear to ρhigh (0.4 %) at 1.15f'tk;
/// `None` above 1.15f'tk (not permitted).  ρ = A's / A (A'p counts for
/// pretensioned members only).
pub fn construction_tension_required_rho(
    sigma: f64,
    ftk_c: f64,
    c: &DesignCoefficients,
) -> Option<f64> {
    if sigma <= 0.0 {
        return Some(0.0);
    }
    let (lo, hi) = (c.cs_tens_low * ftk_c, c.cs_tens_high * ftk_c);
    if sigma <= lo {
        return Some(c.cs_rho_low);
    }
    if sigma > hi * (1.0 + 1e-12) {
        return None;
    }
    let w = ((sigma - lo) / (hi - lo)).clamp(0.0, 1.0);
    Some(c.cs_rho_low + w * (c.cs_rho_high - c.cs_rho_low))
}

// ── Torsion (§5.5 style, partial) ──────────────────────────────────────

/// Torsional geometry of a section (mm, mm², mm³).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorsionProps {
    /// Bounding-box width / depth.
    pub b: f64,
    pub h: f64,
    /// Plastic torsional section modulus Wt.
    pub wt: f64,
    /// Area enclosed by the stirrup centreline Acor and its perimeter.
    pub acor: f64,
    pub ucor: f64,
    /// True when the section has a hole (box-like).
    pub box_like: bool,
    /// Minimum wall thickness of a box (0 for solid).
    pub tw_min: f64,
}

fn rect_wt(b: f64, h: f64) -> f64 {
    let (s, l) = if b <= h { (b, h) } else { (h, b) };
    s * s * (3.0 * l - s) / 6.0
}

fn bbox(l: &[[f64; 2]]) -> (f64, f64) {
    let (mut x0, mut x1, mut y0, mut y1) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for q in l {
        x0 = x0.min(q[0]);
        x1 = x1.max(q[0]);
        y0 = y0.min(q[1]);
        y1 = y1.max(q[1]);
    }
    (x1 - x0, y1 - y0)
}

/// Torsion geometry from the section outline; `inset` = stirrup
/// centreline inset from the faces (mm).  Solid sections use the
/// bounding rectangle (T / I sections: partial approximation); box
/// sections subtract the inner rectangle from Wt and take Acor on the
/// wall centrelines (partial, secondary-source form).
pub fn torsion_props(sec: &DesignSection, inset: f64) -> TorsionProps {
    let (b, h) = bbox(&sec.outer);
    let inset = inset.max(0.0).min(0.45 * b.min(h));
    if let Some(hole) = sec
        .holes
        .iter()
        .max_by(|a, c| {
            let (ba, ha) = bbox(a);
            let (bc, hc) = bbox(c);
            (ba * ha).total_cmp(&(bc * hc))
        })
        .filter(|hole| {
            let (bh, hh) = bbox(hole);
            bh > 0.0 && hh > 0.0 && bh < b && hh < h
        })
    {
        let (bh, hh) = bbox(hole);
        let bc = 0.5 * (b + bh);
        let hc = 0.5 * (h + hh);
        TorsionProps {
            b,
            h,
            wt: (rect_wt(b, h) - rect_wt(bh, hh)).max(0.0),
            acor: bc * hc,
            ucor: 2.0 * (bc + hc),
            box_like: true,
            tw_min: 0.5 * (b - bh).min(h - hh),
        }
    } else {
        let bc = (b - 2.0 * inset).max(0.0);
        let hc = (h - 2.0 * inset).max(0.0);
        TorsionProps {
            b,
            h,
            wt: rect_wt(b, h),
            acor: bc * hc,
            ucor: 2.0 * (bc + hc),
            box_like: false,
            tw_min: 0.0,
        }
    }
}

/// Shear–torsion interaction factor βt (partial form).
pub fn shear_torsion_beta(v: f64, t: f64, wt: f64, b: f64, h0: f64, c: &DesignCoefficients) -> f64 {
    let denom = 1.0 + c.beta_t_den * v.abs() * wt / (t.abs().max(1.0) * b * h0);
    (c.beta_t_num / denom).clamp(0.5, 1.0)
}

/// Torsion inputs (N, mm, MPa).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorsionInput {
    pub ftd: f64,
    pub fcu_k: f64,
    /// One-leg stirrup area Ast1 at spacing sv, fsv.
    pub ast1: f64,
    pub sv: f64,
    pub fsv: f64,
    /// Longitudinal torsion steel Astl (all around), fsd.
    pub astl: f64,
    pub fsd: f64,
    /// Mean precompression σpc (MPa, ≥ 0).
    pub sigma_pc: f64,
    /// βt (1.0 for pure torsion).
    pub beta_t: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TorsionResult {
    pub tu: f64,
    pub tu_conc: f64,
    pub tu_steel: f64,
    pub tu_prestress: f64,
    pub zeta: f64,
    pub rho_sv: f64,
    pub rho_sv_min: f64,
    pub rho_tl: f64,
    /// Section-size stress limit (MPa).
    pub section_limit: f64,
}

/// Pure / combined torsion capacity Tu (N·mm), space-truss analogy:
/// `k1·βt·ftd·Wt + k2·√ζ·fsv·(Ast1/sv)·Acor + k3·σpc·Wt` (partial).
pub fn torsion_capacity(
    p: &TorsionProps,
    i: &TorsionInput,
    c: &DesignCoefficients,
) -> TorsionResult {
    let zeta_raw = if i.fsv > 0.0 && i.ast1 > 0.0 && p.ucor > 0.0 {
        i.fsd * i.astl * i.sv / (i.fsv * i.ast1 * p.ucor)
    } else {
        0.0
    };
    let zeta = zeta_raw.clamp(c.torsion_zeta_min, c.torsion_zeta_max);
    let tu_conc = c.torsion_conc * i.beta_t * i.ftd * p.wt;
    let tu_steel = if i.sv > 0.0 {
        c.torsion_steel * zeta.sqrt() * i.fsv * (i.ast1 / i.sv) * p.acor
    } else {
        0.0
    };
    let tu_prestress = c.torsion_prestress * i.sigma_pc.max(0.0) * p.wt;
    TorsionResult {
        tu: tu_conc + tu_steel + tu_prestress,
        tu_conc,
        tu_steel,
        tu_prestress,
        zeta,
        rho_sv: if i.sv > 0.0 && p.b > 0.0 {
            // Both legs of a closed stirrup.
            2.0 * i.ast1 / (i.sv * p.b)
        } else {
            0.0
        },
        rho_sv_min: if i.fsv > 0.0 {
            c.torsion_stirrup_min * i.ftd / i.fsv
        } else {
            0.0
        },
        rho_tl: if p.b * p.h > 0.0 {
            i.astl / (p.b * p.h)
        } else {
            0.0
        },
        section_limit: c.torsion_section * i.fcu_k.sqrt(),
    }
}

/// Minimum longitudinal torsion reinforcement ratio (partial form);
/// `v` / `t` demands (N, N·mm), `b` web width (mm).
pub fn torsion_long_min(v: f64, t: f64, b: f64, ftd: f64, fsd: f64, c: &DesignCoefficients) -> f64 {
    if fsd <= 0.0 || b <= 0.0 {
        return 0.0;
    }
    let ratio = if v.abs() > 1.0 {
        (t.abs() / (v.abs() * b)).sqrt().min(2.0)
    } else {
        2.0
    };
    c.torsion_long_min * ratio * ftd / fsd
}

// ── Eccentric compression / tension (§5.3 style, partial) ─────────────

/// One steel layer of an oriented section (compression edge = top).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteelLayer {
    pub area: f64,
    /// Depth from the compression (top) edge (mm).
    pub depth: f64,
    /// Tension / compression design strengths (MPa).
    pub f_tension: f64,
    pub f_compression: f64,
    pub e_mod: f64,
    /// Initial (prestress) stress, tension positive (MPa); 0 for rebar.
    pub prestress: f64,
}

/// Inputs of the N–M interaction calculation.
#[derive(Debug, Clone, PartialEq)]
pub struct NmInput {
    pub fcd: f64,
    pub fcu_k: f64,
    pub layers: Vec<SteelLayer>,
}

/// One interaction point: Nc (N, compression +), M (N·mm, sagging +).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NmPoint {
    pub nc: f64,
    pub m: f64,
    /// Neutral-axis depth c (mm) that produced the point.
    pub c: f64,
}

/// Strain-compatibility point for neutral-axis depth `c` from the
/// compression edge: rectangular stress block (β, εcu of §5.1.4/5.1.5,
/// verified) + elastic–perfectly-plastic steel with prestrain.
pub fn nm_point(sec: &DesignSection, i: &NmInput, c: f64) -> NmPoint {
    let g = sec.gross();
    let h = g.h();
    let (beta, eps_cu) = block_params(i.fcu_k);
    let c = c.max(1e-6);
    let x = (beta * c).min(h);
    let (ac, dc) = sec.block(x);
    let fc = i.fcd * ac;
    let d_centroid = g.y_top - g.yc;
    let mut nc = fc;
    let mut m = fc * (d_centroid - dc);
    for l in &i.layers {
        if l.area <= 0.0 {
            continue;
        }
        let eps_t = eps_cu * (l.depth - c) / c;
        let sigma = (l.prestress + l.e_mod * eps_t).clamp(-l.f_compression, l.f_tension);
        let f_comp = -sigma * l.area;
        nc += f_comp;
        m += f_comp * (d_centroid - l.depth);
    }
    NmPoint { nc, m, c }
}

/// Interaction curve: pure tension → balanced → pure compression,
/// sorted by Nc.  `n` sweep points plus the two end points.
pub fn interaction_curve(sec: &DesignSection, i: &NmInput, n: usize) -> Vec<NmPoint> {
    let h = sec.gross().h().max(1.0);
    let n = n.max(8);
    let mut pts = Vec::with_capacity(n + 2);
    // Pure tension end point (analytic: all steel at f_tension).
    {
        let g = sec.gross();
        let d_centroid = g.y_top - g.yc;
        let (mut nc, mut m) = (0.0, 0.0);
        for l in &i.layers {
            let f_comp = -l.f_tension * l.area;
            nc += f_comp;
            m += f_comp * (d_centroid - l.depth);
        }
        pts.push(NmPoint { nc, m, c: 0.0 });
    }
    for k in 0..n {
        // Log sweep c/h from 0.02 to 4.
        let w = k as f64 / (n - 1) as f64;
        let c = h * (0.02f64.ln() + w * (4.0f64.ln() - 0.02f64.ln())).exp();
        pts.push(nm_point(sec, i, c));
    }
    pts.push(nm_point(sec, i, 20.0 * h));
    pts.sort_by(|a, b| a.nc.total_cmp(&b.nc));
    pts
}

/// Moment capacity at axial force `nc` by interpolation of the curve;
/// `None` when `nc` is outside the curve (axial failure).
pub fn moment_capacity_at(curve: &[NmPoint], nc: f64) -> Option<f64> {
    if curve.is_empty() || nc < curve.first()?.nc || nc > curve.last()?.nc {
        return None;
    }
    for w in curve.windows(2) {
        if nc >= w[0].nc && nc <= w[1].nc {
            let dn = w[1].nc - w[0].nc;
            if dn.abs() < 1e-9 {
                return Some(w[0].m.abs().max(w[1].m.abs()));
            }
            let t = (nc - w[0].nc) / dn;
            return Some((w[0].m + t * (w[1].m - w[0].m)).abs());
        }
    }
    curve.last().map(|p| p.m.abs())
}

/// Second-order magnification η of the moment (partial GB-style form):
/// `η = 1 + (l0/h)²·ζ1·ζ2 / (den·e0/h0)`, ≥ 1.
#[allow(clippy::too_many_arguments)]
pub fn magnification_eta(
    l0: f64,
    h: f64,
    h0: f64,
    e0: f64,
    nc: f64,
    fcd: f64,
    area: f64,
    c: &DesignCoefficients,
) -> f64 {
    if nc <= 0.0 || h <= 0.0 || h0 <= 0.0 || e0 <= 0.0 {
        return 1.0;
    }
    let zeta1 = (c.eta_zeta1_coef * fcd * area / nc).min(1.0);
    let zeta2 = (c.eta_zeta2_base - c.eta_zeta2_slope * l0 / h).clamp(0.0, 1.0);
    1.0 + (l0 / h).powi(2) * zeta1 * zeta2 / (c.eta_den * e0 / h0)
}

/// Axial-compression stability factor φ(λ) (partial fit of the
/// stability table; λ = l0 / i or l0 / b as supplied).
pub fn stability_phi(lambda: f64, c: &DesignCoefficients) -> f64 {
    let d = (lambda - c.phi_lambda_ref).max(0.0);
    1.0 / (1.0 + c.phi_coef * d.powf(c.phi_exp))
}

#[cfg(test)]
#[path = "psc_design_tests.rs"]
mod tests;
