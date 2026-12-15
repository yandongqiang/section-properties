//! GB 50010-2010 (2015 edition) 《混凝土结构设计规范》 reinforced-concrete
//! member design checks (Civil NX *Design › RC Design*, legacy-rewrite
//! round 2, 2026-12; the legacy-main implementation was reference only).
//!
//! Pure functions on one member section and one set of internal forces;
//! the app collects forces from the analysis combinations and loops over
//! members and design positions (i / mid / j).
//!
//! **Units:** mm, N, MPa (= N/mm²), N·mm.  Axial force `N` is **tension
//! positive**; moment `M` is sagging positive (compression on the top
//! face, tension steel `As` at the bottom).  A negative moment swaps the
//! two faces, so `As` / `As'` are the bottom / top longitudinal areas.
//!
//! Verification status (checked 2026-12-13 against the published standard
//! text at yuanlin8.com 建标库 — clause structure and the text provisions
//! §6.2.5/§6.2.6/§6.3.1/§6.2.22/§8.2.1 are **verified**; formulas printed
//! as images there were cross-checked against the English edition text
//! (Scribd reprint) and the Wikimedia PDF OCR: §6.2.4 Cm/ηns, §6.2.15 +
//! Table 6.2.15 φ, §6.3.4/§6.3.12/§6.3.14 shear, §6.4.4 torsion,
//! §7.2.3/§7.2.5 stiffness are **verified-secondary**.  Material tables
//! (C15–C80, HPB300/HRB400/HRB500) reuse the already-verified
//! [`crate::materials`] rows.  Marked **partial** in
//! [`Coefficients::provenance`]: εcu slope (§6.2.1-5), σs linearisation
//! (§6.2.8-3), small-eccentricity reverse check (§6.2.17-5 form), crack
//! αcr table / σs for eccentric members (§7.1.2), wlim / deflection
//! limits (Tables 3.4.5/3.4.3 bodies), minimum-reinforcement table body
//! (§8.5.1, compression totals by grade), cover minimum (Table 8.2.1
//! body), stirrup minimum ratio, column slenderness limit.  Every such
//! value is GUI-editable with its code default shown.
//!
//! Scope of this round: normal-section flexure (singly/doubly reinforced
//! rectangular, T/I flange, §6.2.10/§6.2.11), axial compression with
//! stability φ (§6.2.15), eccentric compression large/small with Cm·ηns
//! second-order magnification and ea (§6.2.3–§6.2.5, §6.2.17), axial and
//! eccentric tension (§6.2.22/§6.2.23), shear with stirrups and the
//! section limit (§6.3.1/§6.3.4/§6.3.12/§6.3.14), pure torsion and the
//! shear–torsion section limit (§6.4.1/§6.4.4, rectangular only), crack
//! width (§7.1.2, quasi-permanent), deflection stiffness Bs/B/θ
//! (§7.2.2/§7.2.3/§7.2.5), minimum reinforcement (§8.5.1), cover and
//! slenderness detailing.  Circular sections: axial + shear by the
//! §6.3.15 equivalent rectangle, flexure/eccentric by numeric segment
//! integration with point rebar (Appendix E uniform-perimeter rebar is
//! **partial**).  Not modelled (deferred): biaxial eccentric compression
//! (§6.2.21), web-uniform rebar (§6.2.19), spiral confinement (§6.2.16),
//! shear–torsion interaction βt (§6.4.8 — pure torsion + section limit
//! only), punching / local bearing, fatigue, seismic detailing
//! (Chapter 11), frame effective-length computation (§6.2.20 tables —
//! the user enters K / l0 per member), anchorage / lap lengths.

use crate::materials::material_db_lookup;
use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_PARTIAL: &str = "GB 50010-2010 (2015 ed.) table/formula body from secondary sources / memory — re-check against the printed standard";

// ── Materials (reuse the verified material database) ─────────────────────

/// Concrete grade values (MPa) from Tables 4.1.3/4.1.4/4.1.5.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConcreteGrade {
    pub name: &'static str,
    /// Cube strength grade number (30 for C30).
    pub fcu_k: f64,
    pub fck: f64,
    pub ftk: f64,
    pub fc: f64,
    pub ft: f64,
    pub ec: f64,
    pub status: VerificationStatus,
}

/// C15–C80 rows of the material database, in grade order.
pub fn concrete_grades() -> Vec<ConcreteGrade> {
    crate::materials::material_grades("GB 50010-2010")
        .iter()
        .map(|r| {
            let d = |k: &str| {
                r.design
                    .iter()
                    .find(|(s, _)| *s == k)
                    .map_or(0.0, |(_, v)| *v)
            };
            ConcreteGrade {
                name: r.grade,
                fcu_k: r.grade[1..].parse().unwrap_or(0.0),
                fck: d("fck"),
                ftk: d("ftk"),
                fc: d("fc"),
                ft: d("ft"),
                ec: r.e / 1e6,
                status: VerificationStatus::Verified,
            }
        })
        .collect()
}

/// Look a concrete grade up by name (`C30`).
pub fn concrete_grade(name: &str) -> Option<ConcreteGrade> {
    concrete_grades()
        .into_iter()
        .find(|g| g.name.eq_ignore_ascii_case(name))
}

/// Rebar grade values (MPa) from Tables 4.2.2-1/4.2.3-1/4.2.5.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RebarGrade {
    pub name: &'static str,
    pub fyk: f64,
    pub fy: f64,
    pub fy_c: f64,
    pub es: f64,
    /// Plain (smooth) bar — bond coefficient differs in crack width.
    pub plain: bool,
    pub status: VerificationStatus,
}

/// Ordinary rebar rows of the material database.
pub fn rebar_grades() -> Vec<RebarGrade> {
    crate::materials::material_grades("GB 50010-2010 rebar")
        .iter()
        .map(|r| {
            let d = |k: &str| {
                r.design
                    .iter()
                    .find(|(s, _)| *s == k)
                    .map_or(0.0, |(_, v)| *v)
            };
            RebarGrade {
                name: r.grade,
                fyk: d("fyk"),
                fy: d("fy"),
                fy_c: d("fy'"),
                es: r.e / 1e6,
                plain: r.grade.starts_with("HPB"),
                status: VerificationStatus::Verified,
            }
        })
        .collect()
}

/// Look a rebar grade up by name (`HRB400`); `HRB400E` maps to `HRB400`.
pub fn rebar_grade(name: &str) -> Option<RebarGrade> {
    let name = name.strip_suffix('E').unwrap_or(name);
    rebar_grades()
        .into_iter()
        .find(|g| g.name.eq_ignore_ascii_case(name))
        .or_else(|| {
            material_db_lookup("GB 50010-2010 rebar", name).map(|r| RebarGrade {
                name: r.grade,
                fyk: r.strength / 1e6,
                fy: 0.0,
                fy_c: 0.0,
                es: r.e / 1e6,
                plain: false,
                status: VerificationStatus::Partial,
            })
        })
}

// ── Stress-block factors (§6.2.6, §6.2.1, §6.2.7) ────────────────────────

/// α1: 1.0 up to C50, 0.94 at C80, linear between (§6.2.6, verified).
pub fn alpha1(fcu_k: f64) -> f64 {
    if fcu_k <= 50.0 {
        1.0
    } else if fcu_k >= 80.0 {
        0.94
    } else {
        1.0 - 0.06 * (fcu_k - 50.0) / 30.0
    }
}

/// β1: 0.80 up to C50, 0.74 at C80, linear between (§6.2.6, verified).
pub fn beta1(fcu_k: f64) -> f64 {
    if fcu_k <= 50.0 {
        0.80
    } else if fcu_k >= 80.0 {
        0.74
    } else {
        0.80 - 0.06 * (fcu_k - 50.0) / 30.0
    }
}

/// βc (shear section limit): 1.0 up to C50, 0.8 at C80 (§6.3.1, verified).
pub fn beta_c(fcu_k: f64) -> f64 {
    if fcu_k <= 50.0 {
        1.0
    } else if fcu_k >= 80.0 {
        0.8
    } else {
        1.0 - 0.2 * (fcu_k - 50.0) / 30.0
    }
}

/// εcu, non-uniform compression (§6.2.1-5; slope partial).
pub fn eps_cu(fcu_k: f64, c: &Coefficients) -> f64 {
    (c.eps_cu_base - (fcu_k - 50.0).max(0.0) * c.eps_cu_slope).max(0.002)
}

/// Relative balanced compression depth ξb = β1 / (1 + fy/(Es·εcu))
/// (§6.2.7-1).
pub fn xi_b(fcu_k: f64, fy: f64, es: f64, c: &Coefficients) -> f64 {
    beta1(fcu_k) / (1.0 + fy / (es * eps_cu(fcu_k, c)))
}

/// Additional eccentricity ea = max(20 mm, h/30) (§6.2.5, verified).
pub fn ea(h: f64, c: &Coefficients) -> f64 {
    c.ea_min_mm.max(h / c.ea_div)
}

// ── Stability coefficient φ (Table 6.2.15) ───────────────────────────────

/// (l0/i, φ) rows of Table 6.2.15 (verified-secondary).
pub const PHI_TABLE: &[(f64, f64)] = &[
    (28.0, 1.00),
    (35.0, 0.98),
    (42.0, 0.95),
    (48.0, 0.92),
    (55.0, 0.87),
    (62.0, 0.81),
    (69.0, 0.75),
    (76.0, 0.70),
    (83.0, 0.65),
    (90.0, 0.60),
    (97.0, 0.56),
    (104.0, 0.52),
    (111.0, 0.48),
    (118.0, 0.44),
    (125.0, 0.40),
    (132.0, 0.36),
    (139.0, 0.32),
    (146.0, 0.29),
    (153.0, 0.26),
    (160.0, 0.23),
    (167.0, 0.21),
    (174.0, 0.19),
];

/// φ by linear interpolation on l0/i; beyond the table the last value.
pub fn phi_stability(l0_over_i: f64) -> f64 {
    if l0_over_i <= PHI_TABLE[0].0 {
        return 1.0;
    }
    for w in PHI_TABLE.windows(2) {
        if l0_over_i <= w[1].0 {
            let t = (l0_over_i - w[0].0) / (w[1].0 - w[0].0);
            return w[0].1 + t * (w[1].1 - w[0].1);
        }
    }
    PHI_TABLE.last().unwrap().1
}

// ── Coefficients (all GUI-editable) ──────────────────────────────────────

/// Editable code coefficients with provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// γ0 importance factor (§3.3.2; safety class II = 1.0).
    pub gamma0: f64,
    /// εcu base value (§6.2.1-5).
    pub eps_cu_base: f64,
    /// εcu reduction per MPa of fcu,k above 50 (§6.2.1-5).
    pub eps_cu_slope: f64,
    /// ea minimum (mm, §6.2.5).
    pub ea_min_mm: f64,
    /// ea = h / this (§6.2.5).
    pub ea_div: f64,
    /// Cm = a + b·M1/M2 (§6.2.4-2): a.
    pub cm_a: f64,
    /// Cm coefficient b.
    pub cm_b: f64,
    /// ηns denominator 1300 (§6.2.4-3).
    pub eta_ns_den: f64,
    /// ζc = k·fc·A/N (§6.2.4-4).
    pub zeta_c_k: f64,
    /// Axial compression factor 0.9 (§6.2.15).
    pub axial_comp_factor: f64,
    /// αcv for ordinary flexural members (§6.3.4).
    pub alpha_cv_flex: f64,
    /// Shear concrete coefficient, eccentric members 1.75/(λ+1).
    pub shear_conc_ecc: f64,
    /// Axial compression shear term +k·N (§6.3.12).
    pub shear_n_comp: f64,
    /// Axial tension shear term −k·N (§6.3.14).
    pub shear_n_tens: f64,
    /// Section limit hw/b ≤ 4: k·βc·fc·b·h0 (§6.3.1-1).
    pub shear_section_4: f64,
    /// Section limit hw/b ≥ 6: k·βc·fc·b·h0 (§6.3.1-2).
    pub shear_section_6: f64,
    /// Torsion concrete term k·ft·Wt (§6.4.4-1).
    pub torsion_conc: f64,
    /// Torsion stirrup term k·√ζ·fyv·Ast1/s·Acor (§6.4.4-1).
    pub torsion_steel: f64,
    /// ζ lower bound (§6.4.4).
    pub zeta_min: f64,
    /// ζ upper bound (§6.4.4).
    pub zeta_max: f64,
    /// αcr, flexure / eccentric compression (Table 7.1.2-1).
    pub crack_alpha_flex: f64,
    /// αcr, axial tension.
    pub crack_alpha_axial: f64,
    /// αcr, eccentric tension.
    pub crack_alpha_ecc_tens: f64,
    /// ψ = a − b·ftk/(ρte·σs) (§7.1.2-2): a.
    pub crack_psi_a: f64,
    /// ψ coefficient b.
    pub crack_psi_b: f64,
    /// Crack width limit wlim (mm, Table 3.4.5 environment class I).
    pub w_lim: f64,
    /// Bs denominator a·ψ + b + c·αE·ρ/(1+d·γf′) (§7.2.3-1): a.
    pub bs_a: f64,
    /// Bs coefficient b.
    pub bs_b: f64,
    /// Bs coefficient c.
    pub bs_c: f64,
    /// Bs coefficient d.
    pub bs_d: f64,
    /// θ = a − b·ρ′/ρ (§7.2.5): a (ρ′ = 0 → 2.0).
    pub theta_a: f64,
    /// θ coefficient b (ρ′ = ρ → 1.6).
    pub theta_b: f64,
    /// Deflection limit denominator L/n (Table 3.4.3 default).
    pub defl_limit_den: f64,
    /// Minimum tension ratio base (§8.5.1, fraction).
    pub rho_min_tens_base: f64,
    /// Minimum tension ratio 45·ft/fy percent → k·ft/fy (§8.5.1).
    pub rho_min_tens_k: f64,
    /// Minimum compression ratio, one side (§8.5.1).
    pub rho_min_comp_side: f64,
    /// Minimum compression ratio, total, fy ≤ 300 MPa grade.
    pub rho_min_comp_total_300: f64,
    /// Minimum compression ratio, total, 400 MPa grade.
    pub rho_min_comp_total_400: f64,
    /// Minimum compression ratio, total, 500 MPa grade.
    pub rho_min_comp_total_500: f64,
    /// Maximum total longitudinal ratio, compression members.
    pub rho_max_comp: f64,
    /// Minimum stirrup ratio ρsv,min = k·ft/fyv.
    pub rho_sv_min_k: f64,
    /// Minimum cover, beam/column (mm, Table 8.2.1 environment I).
    pub cover_min: f64,
    /// Column slenderness limit l0/b.
    pub lambda_limit_l0b: f64,
    /// Biaxial eccentric-compression contour exponent α (§6.2.21
    /// style, partial): (Mx/Mux)^α + (My/Muy)^α ≤ 1.
    pub biaxial_alpha: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            gamma0: 1.0,
            eps_cu_base: 0.0033,
            eps_cu_slope: 1e-5,
            ea_min_mm: 20.0,
            ea_div: 30.0,
            cm_a: 0.7,
            cm_b: 0.3,
            eta_ns_den: 1300.0,
            zeta_c_k: 0.5,
            axial_comp_factor: 0.9,
            alpha_cv_flex: 0.7,
            shear_conc_ecc: 1.75,
            shear_n_comp: 0.07,
            shear_n_tens: 0.2,
            shear_section_4: 0.25,
            shear_section_6: 0.2,
            torsion_conc: 0.35,
            torsion_steel: 1.2,
            zeta_min: 0.6,
            zeta_max: 1.7,
            crack_alpha_flex: 1.9,
            crack_alpha_axial: 2.1,
            crack_alpha_ecc_tens: 2.4,
            crack_psi_a: 1.1,
            crack_psi_b: 0.65,
            w_lim: 0.3,
            bs_a: 1.15,
            bs_b: 0.2,
            bs_c: 6.0,
            bs_d: 3.5,
            theta_a: 2.0,
            theta_b: 0.4,
            defl_limit_den: 250.0,
            rho_min_tens_base: 0.002,
            rho_min_tens_k: 0.45,
            rho_min_comp_side: 0.002,
            rho_min_comp_total_300: 0.006,
            rho_min_comp_total_400: 0.0055,
            rho_min_comp_total_500: 0.005,
            rho_max_comp: 0.05,
            rho_sv_min_k: 0.24,
            cover_min: 20.0,
            lambda_limit_l0b: 30.0,
            biaxial_alpha: 1.5,
        }
    }
}

impl Coefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Coefficients::default();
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
                "γ0 结构重要性系数",
                "",
                d.gamma0,
                Verified,
                "GB 50010-2010 §3.3.2 (二级 1.0)",
            ),
            p(
                "eps_cu_base",
                "εcu 基准值",
                "",
                d.eps_cu_base,
                Partial,
                "GB 50010-2010 Eq. (6.2.1-5) (form partial)",
            ),
            p(
                "eps_cu_slope",
                "εcu 折减斜率 /MPa",
                "",
                d.eps_cu_slope,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "ea_min_mm",
                "ea 附加偏心距最小值",
                "mm",
                d.ea_min_mm,
                Verified,
                "GB 50010-2010 §6.2.5",
            ),
            p(
                "ea_div",
                "ea = h/除数",
                "",
                d.ea_div,
                Verified,
                "GB 50010-2010 §6.2.5",
            ),
            p(
                "cm_a",
                "Cm = a+b·M1/M2 之 a",
                "",
                d.cm_a,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.2.4-2)",
            ),
            p(
                "cm_b",
                "Cm 系数 b",
                "",
                d.cm_b,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.2.4-2)",
            ),
            p(
                "eta_ns_den",
                "ηns 分母",
                "",
                d.eta_ns_den,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.2.4-3)",
            ),
            p(
                "zeta_c_k",
                "ζc = k·fc·A/N 之 k",
                "",
                d.zeta_c_k,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.2.4-4)",
            ),
            p(
                "axial_comp_factor",
                "轴心受压系数 0.9",
                "",
                d.axial_comp_factor,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.2.15)",
            ),
            p(
                "alpha_cv_flex",
                "αcv 一般受弯构件",
                "",
                d.alpha_cv_flex,
                VerifiedSecondary,
                "GB 50010-2010 §6.3.4",
            ),
            p(
                "shear_conc_ecc",
                "偏心构件受剪混凝土系数 1.75/(λ+1)",
                "",
                d.shear_conc_ecc,
                VerifiedSecondary,
                "GB 50010-2010 §6.3.12/§6.3.14",
            ),
            p(
                "shear_n_comp",
                "受剪轴压项 +k·N",
                "",
                d.shear_n_comp,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.3.12)",
            ),
            p(
                "shear_n_tens",
                "受剪轴拉项 −k·N",
                "",
                d.shear_n_tens,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.3.14)",
            ),
            p(
                "shear_section_4",
                "受剪截面限制 hw/b≤4",
                "",
                d.shear_section_4,
                Verified,
                "GB 50010-2010 Eq. (6.3.1-1)",
            ),
            p(
                "shear_section_6",
                "受剪截面限制 hw/b≥6",
                "",
                d.shear_section_6,
                Verified,
                "GB 50010-2010 Eq. (6.3.1-2)",
            ),
            p(
                "torsion_conc",
                "受扭混凝土项 k·ft·Wt",
                "",
                d.torsion_conc,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.4.4-1)",
            ),
            p(
                "torsion_steel",
                "受扭箍筋项系数",
                "",
                d.torsion_steel,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (6.4.4-1)",
            ),
            p(
                "zeta_min",
                "ζ 配筋强度比下限",
                "",
                d.zeta_min,
                VerifiedSecondary,
                "GB 50010-2010 §6.4.4",
            ),
            p(
                "zeta_max",
                "ζ 配筋强度比上限",
                "",
                d.zeta_max,
                VerifiedSecondary,
                "GB 50010-2010 §6.4.4",
            ),
            p(
                "crack_alpha_flex",
                "αcr 受弯/偏压",
                "",
                d.crack_alpha_flex,
                Partial,
                "GB 50010-2010 Table 7.1.2-1 (body partial)",
            ),
            p(
                "crack_alpha_axial",
                "αcr 轴心受拉",
                "",
                d.crack_alpha_axial,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "crack_alpha_ecc_tens",
                "αcr 偏心受拉",
                "",
                d.crack_alpha_ecc_tens,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "crack_psi_a",
                "ψ = a−b·ftk/(ρte·σs) 之 a",
                "",
                d.crack_psi_a,
                Partial,
                "GB 50010-2010 Eq. (7.1.2-2) (partial)",
            ),
            p(
                "crack_psi_b",
                "ψ 系数 b",
                "",
                d.crack_psi_b,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "w_lim",
                "裂缝宽度限值 wlim (一类环境)",
                "mm",
                d.w_lim,
                Partial,
                "GB 50010-2010 Table 3.4.5 (body partial)",
            ),
            p(
                "bs_a",
                "Bs 分母 a·ψ",
                "",
                d.bs_a,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (7.2.3-1)",
            ),
            p(
                "bs_b",
                "Bs 分母常数 b",
                "",
                d.bs_b,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (7.2.3-1)",
            ),
            p(
                "bs_c",
                "Bs 系数 c·αE·ρ",
                "",
                d.bs_c,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (7.2.3-1)",
            ),
            p(
                "bs_d",
                "Bs 系数 1+d·γf′",
                "",
                d.bs_d,
                VerifiedSecondary,
                "GB 50010-2010 Eq. (7.2.3-1)",
            ),
            p(
                "theta_a",
                "θ = a−b·ρ′/ρ 之 a",
                "",
                d.theta_a,
                VerifiedSecondary,
                "GB 50010-2010 §7.2.5",
            ),
            p(
                "theta_b",
                "θ 系数 b",
                "",
                d.theta_b,
                VerifiedSecondary,
                "GB 50010-2010 §7.2.5",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n",
                "",
                d.defl_limit_den,
                Partial,
                "GB 50010-2010 Table 3.4.3 (body partial)",
            ),
            p(
                "rho_min_tens_base",
                "受拉最小配筋率基准",
                "",
                d.rho_min_tens_base,
                VerifiedSecondary,
                "GB 50010-2010 §8.5.1",
            ),
            p(
                "rho_min_tens_k",
                "受拉最小配筋率 k·ft/fy",
                "",
                d.rho_min_tens_k,
                VerifiedSecondary,
                "GB 50010-2010 §8.5.1 (45ft/fy %)",
            ),
            p(
                "rho_min_comp_side",
                "受压一侧最小配筋率",
                "",
                d.rho_min_comp_side,
                Partial,
                "GB 50010-2010 Table 8.5.1 (body partial)",
            ),
            p(
                "rho_min_comp_total_300",
                "受压全部最小配筋率 (300级)",
                "",
                d.rho_min_comp_total_300,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "rho_min_comp_total_400",
                "受压全部最小配筋率 (400级)",
                "",
                d.rho_min_comp_total_400,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "rho_min_comp_total_500",
                "受压全部最小配筋率 (500级)",
                "",
                d.rho_min_comp_total_500,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "rho_max_comp",
                "受压全部最大配筋率",
                "",
                d.rho_max_comp,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "rho_sv_min_k",
                "最小配箍率 k·ft/fyv",
                "",
                d.rho_sv_min_k,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "cover_min",
                "保护层最小厚度 (梁柱杆/一类)",
                "mm",
                d.cover_min,
                Partial,
                "GB 50010-2010 Table 8.2.1 (body partial)",
            ),
            p(
                "lambda_limit_l0b",
                "柱长细比限值 l0/b",
                "",
                d.lambda_limit_l0b,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "biaxial_alpha",
                "双向偏压轮廓指数 α (§6.2.21)",
                "",
                d.biaxial_alpha,
                Partial,
                SRC_PARTIAL,
            ),
        ]
    }
}

// ── Section / member / forces ────────────────────────────────────────────

/// Section shape family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShapeKind {
    Rect,
    Tee,
    I,
    Circular,
}

impl ShapeKind {
    pub fn label(self) -> &'static str {
        match self {
            ShapeKind::Rect => "Rectangular",
            ShapeKind::Tee => "T-section",
            ShapeKind::I => "I-section",
            ShapeKind::Circular => "Circular",
        }
    }
}

/// Section geometry (mm).  `b` = web width, `bf_top/hf_top` compression
/// flange for sagging, `bf_bot/hf_bot` tension flange; rectangular:
/// flanges = b / 0.  Circular: `b = h = d`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Section {
    pub kind: ShapeKind,
    pub b: f64,
    pub h: f64,
    pub bf_top: f64,
    pub hf_top: f64,
    pub bf_bot: f64,
    pub hf_bot: f64,
}

impl Section {
    pub fn rect(b: f64, h: f64) -> Self {
        Self {
            kind: ShapeKind::Rect,
            b,
            h,
            bf_top: b,
            hf_top: 0.0,
            bf_bot: b,
            hf_bot: 0.0,
        }
    }
    /// Gross area (mm²).
    pub fn area(&self) -> f64 {
        match self.kind {
            ShapeKind::Circular => std::f64::consts::PI * self.h * self.h / 4.0,
            _ => {
                self.b * self.h
                    + (self.bf_top - self.b).max(0.0) * self.hf_top
                    + (self.bf_bot - self.b).max(0.0) * self.hf_bot
            }
        }
    }
    /// Radii of gyration (strong, weak) in mm, gross section.
    pub fn radii(&self) -> (f64, f64) {
        match self.kind {
            ShapeKind::Circular => (self.h / 4.0, self.h / 4.0),
            _ => {
                // Strong axis: composite rectangles about the centroid
                // (approximated at h/2 for flange asymmetry — partial).
                let a = self.area();
                let i_strong = self.b * self.h.powi(3) / 12.0
                    + (self.bf_top - self.b).max(0.0)
                        * self.hf_top
                        * (self.h / 2.0 - self.hf_top / 2.0).powi(2)
                    + (self.bf_bot - self.b).max(0.0)
                        * self.hf_bot
                        * (self.h / 2.0 - self.hf_bot / 2.0).powi(2);
                let i_weak = self.h * self.b.powi(3) / 12.0
                    + self.hf_top * ((self.bf_top.powi(3) - self.b.powi(3)) / 12.0).max(0.0)
                    + self.hf_bot * ((self.bf_bot.powi(3) - self.b.powi(3)) / 12.0).max(0.0);
                ((i_strong / a).sqrt(), (i_weak / a).sqrt())
            }
        }
    }
    /// Web height hw for the shear section limit (§6.3.1).
    pub fn hw(&self, h0: f64) -> f64 {
        match self.kind {
            ShapeKind::Rect | ShapeKind::Circular => h0,
            ShapeKind::Tee => (h0 - self.hf_top).max(0.0),
            ShapeKind::I => (self.h - self.hf_top - self.hf_bot).max(0.0),
        }
    }
    /// Torsional plastic modulus Wt (mm³), rectangular part (§6.4.3-1:
    /// b²(3h−b)/6 with b the short side).  T/I flanges are not added
    /// (partial — web rectangle only, conservative).
    pub fn wt(&self) -> f64 {
        let (s, l) = if self.b <= self.h {
            (self.b, self.h)
        } else {
            (self.h, self.b)
        };
        s * s * (3.0 * l - s) / 6.0
    }
}

/// Reinforcement and design parameters of one member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberParams {
    /// Bottom longitudinal area As (mm²).
    pub as_bot: f64,
    /// Top longitudinal area As' (mm²).
    pub as_top: f64,
    /// Stirrup area per spacing Av/s (mm²/mm, all legs).
    pub av_s: f64,
    /// Single-leg stirrup area Ast1 (mm²) for torsion; 0 = av_s/2·s…
    /// caller supplies ast1_s = Ast1/s directly.
    pub ast1_s: f64,
    /// Torsion longitudinal area Astl (mm²); 0 = as_bot + as_top.
    pub astl: f64,
    /// Cover to stirrup outside cs (mm).
    pub cover: f64,
    /// as / as' : steel centroid to face (mm), bottom / top.
    pub a_s: f64,
    pub a_s_top: f64,
    /// Longitudinal bar diameter (mm) for crack width deq.
    pub bar_dia: f64,
    /// Effective lengths l0 strong / weak (mm).
    pub l0x: f64,
    pub l0y: f64,
    /// Member length (mm) for deflection.
    pub length: f64,
    /// Concentrated-load shear (αcv = 1.75/(λ+1) instead of 0.7).
    pub concentrated_shear: bool,
    /// Design mode: solve required As (symmetric when `symmetric`).
    pub design_mode: bool,
    pub symmetric: bool,
}

/// Internal forces at one design position (N tension +, M sagging +,
/// V and T magnitudes used).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Forces {
    pub n: f64,
    pub m: f64,
    pub v: f64,
    pub t: f64,
}

/// Material design values of one member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Materials {
    pub fcu_k: f64,
    pub fc: f64,
    pub ft: f64,
    pub ftk: f64,
    pub ec: f64,
    pub fy: f64,
    pub fy_c: f64,
    pub fyv: f64,
    pub es: f64,
    pub plain_bar: bool,
}

/// One check outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub kind: CheckKind,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub detail: Vec<(&'static str, f64)>,
}

impl Check {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

/// Check kinds, in report order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CheckKind {
    Flexure,
    AxialCompression,
    EccentricCompression,
    BiaxialCompression,
    AxialTension,
    EccentricTension,
    Shear,
    ShearSection,
    Torsion,
    CrackWidth,
    Deflection,
    MinReinforcement,
    Detailing,
}

impl CheckKind {
    pub const ALL: [CheckKind; 13] = [
        CheckKind::Flexure,
        CheckKind::AxialCompression,
        CheckKind::EccentricCompression,
        CheckKind::BiaxialCompression,
        CheckKind::AxialTension,
        CheckKind::EccentricTension,
        CheckKind::Shear,
        CheckKind::ShearSection,
        CheckKind::Torsion,
        CheckKind::CrackWidth,
        CheckKind::Deflection,
        CheckKind::MinReinforcement,
        CheckKind::Detailing,
    ];
    pub fn label(self) -> &'static str {
        match self {
            CheckKind::Flexure => "Flexure (normal section)",
            CheckKind::AxialCompression => "Axial compression (stability φ)",
            CheckKind::EccentricCompression => "Eccentric compression",
            CheckKind::BiaxialCompression => "Biaxial eccentric compression (contour)",
            CheckKind::AxialTension => "Axial tension",
            CheckKind::EccentricTension => "Eccentric tension",
            CheckKind::Shear => "Shear (inclined section)",
            CheckKind::ShearSection => "Shear section limit",
            CheckKind::Torsion => "Torsion",
            CheckKind::CrackWidth => "Crack width",
            CheckKind::Deflection => "Deflection",
            CheckKind::MinReinforcement => "Minimum reinforcement",
            CheckKind::Detailing => "Detailing (cover / slenderness)",
        }
    }
    pub fn clause(self) -> &'static str {
        match self {
            CheckKind::Flexure => "6.2.10/6.2.11",
            CheckKind::AxialCompression => "6.2.15",
            CheckKind::EccentricCompression => "6.2.17",
            CheckKind::BiaxialCompression => "6.2.21",
            CheckKind::AxialTension => "6.2.22",
            CheckKind::EccentricTension => "6.2.23",
            CheckKind::Shear => "6.3.4/6.3.12",
            CheckKind::ShearSection => "6.3.1",
            CheckKind::Torsion => "6.4.4",
            CheckKind::CrackWidth => "7.1.2",
            CheckKind::Deflection => "7.2.2",
            CheckKind::MinReinforcement => "8.5.1",
            CheckKind::Detailing => "8.2.1",
        }
    }
    pub fn group(self) -> u8 {
        match self {
            CheckKind::Flexure => 0,
            CheckKind::AxialCompression
            | CheckKind::EccentricCompression
            | CheckKind::BiaxialCompression => 1,
            CheckKind::AxialTension | CheckKind::EccentricTension => 2,
            CheckKind::Shear | CheckKind::ShearSection | CheckKind::Torsion => 3,
            CheckKind::CrackWidth | CheckKind::Deflection => 4,
            CheckKind::MinReinforcement | CheckKind::Detailing => 5,
        }
    }
}

/// Required reinforcement from design mode (one force set).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Required {
    /// Required bottom As (mm²).
    pub as_bot: f64,
    /// Required top As' (mm²).
    pub as_top: f64,
    /// Required Av/s (mm²/mm).
    pub av_s: f64,
    /// True when even the search bound was insufficient.
    pub insufficient: bool,
}

/// Result of checking one member under one force set.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberResult {
    pub checks: Vec<Check>,
    pub warnings: Vec<&'static str>,
    pub required: Required,
}

impl MemberResult {
    pub fn governing(&self) -> Option<&Check> {
        self.checks
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
    }
}

// ── Normal-section equilibrium ───────────────────────────────────────────

/// Oriented section for a moment sign: compression flange on top.
struct Oriented {
    b: f64,
    h: f64,
    bf_c: f64,
    hf_c: f64,
    bf_t: f64,
    hf_t: f64,
    circular: bool,
}

impl Oriented {
    fn of(sec: &Section, sagging: bool) -> Self {
        let (bf_c, hf_c, bf_t, hf_t) = if sagging {
            (sec.bf_top, sec.hf_top, sec.bf_bot, sec.hf_bot)
        } else {
            (sec.bf_bot, sec.hf_bot, sec.bf_top, sec.hf_top)
        };
        Self {
            b: sec.b,
            h: sec.h,
            bf_c,
            hf_c,
            bf_t,
            hf_t,
            circular: sec.kind == ShapeKind::Circular,
        }
    }
    /// Concrete compression force C (N) and its centroid depth y (mm
    /// from the compression face) for stress-block depth x.
    fn concrete(&self, x: f64, a1fc: f64) -> (f64, f64) {
        if x <= 0.0 {
            return (0.0, 0.0);
        }
        if self.circular {
            let r = self.h / 2.0;
            let x = x.min(2.0 * r);
            let theta = ((r - x) / r).clamp(-1.0, 1.0).acos();
            let area = r * r * theta - (r - x) * (2.0 * r * x - x * x).max(0.0).sqrt();
            if area <= 0.0 {
                return (0.0, 0.0);
            }
            // Centroid distance from centre toward the compression face.
            let dist = 2.0 / 3.0 * (2.0 * r * x - x * x).max(0.0).powf(1.5) / area;
            return (a1fc * area, r - dist);
        }
        // Rectangles: web b×x, compression flange overhang, and (I
        // section, deep compression zone) tension-flange overhang.
        let mut parts: Vec<(f64, f64)> = vec![(self.b * x, x / 2.0)];
        if self.hf_c > 0.0 && self.bf_c > self.b {
            let d = x.min(self.hf_c);
            parts.push(((self.bf_c - self.b) * d, d / 2.0));
        }
        if self.hf_t > 0.0 && self.bf_t > self.b && x > self.h - self.hf_t {
            let d = (x - (self.h - self.hf_t)).min(self.hf_t);
            parts.push(((self.bf_t - self.b) * d, self.h - self.hf_t + d / 2.0));
        }
        let area: f64 = parts.iter().map(|p| p.0).sum();
        let moment: f64 = parts.iter().map(|p| p.0 * p.1).sum();
        (a1fc * area, if area > 0.0 { moment / area } else { 0.0 })
    }
}

/// Tension-steel stress σs (MPa, tension +) at relative depth ξ
/// (§6.2.8: fy up to ξb, then linear to 0 at ξ = β1, partial form).
fn sigma_s(xi: f64, xi_b: f64, beta1: f64, fy: f64, fy_c: f64) -> f64 {
    if xi <= xi_b {
        fy
    } else {
        (fy * (xi - beta1) / (xi_b - beta1)).clamp(-fy_c, fy)
    }
}

struct NormalSolution {
    x: f64,
    xi: f64,
    /// Moment capacity about the tension steel (N·mm).
    mu_about_as: f64,
}

/// Solve normal-section equilibrium for compression-positive axial
/// force `nc` (negative = tension) and return the moment capacity
/// about the tension steel.  `as_t` tension steel, `as_c` compression
/// steel (areas mm²), `a_s`/`a_s_c` their face distances.
#[allow(clippy::too_many_arguments)]
fn solve_normal(
    o: &Oriented,
    mat: &Materials,
    c: &Coefficients,
    nc: f64,
    as_t: f64,
    as_c: f64,
    a_s: f64,
    a_s_c: f64,
) -> NormalSolution {
    let h0 = o.h - a_s;
    let a1fc = alpha1(mat.fcu_k) * mat.fc;
    let xb = xi_b(mat.fcu_k, mat.fy, mat.es, c);
    let b1 = beta1(mat.fcu_k);
    let resid = |x: f64| {
        let (conc, _) = o.concrete(x, a1fc);
        conc + mat.fy_c * as_c - sigma_s(x / h0, xb, b1, mat.fy, mat.fy_c) * as_t - nc
    };
    let (mut lo, mut hi) = (0.0, 1.6 * o.h);
    if resid(hi) < 0.0 {
        lo = hi;
    } else {
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if resid(mid) < 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
    }
    let x = 0.5 * (lo + hi);
    let (conc, y) = o.concrete(x, a1fc);
    // §6.2.14: when x < 2a_s' the compression steel may not yield;
    // capacity about As' then governs flexure — applied by caller via
    // the min() below for the pure-flexure case only.
    let mu = conc * (h0 - y) + mat.fy_c * as_c * (h0 - a_s_c);
    NormalSolution {
        x,
        xi: x / h0,
        mu_about_as: mu,
    }
}

/// Cm·ηns second-order magnification (§6.2.3/§6.2.4).  `m1`, `m2` are
/// the end moments (signed so single curvature gives m1/m2 > 0, |m2|
/// the larger), `nc` compression (N), `lc` calculation length (mm).
/// Returns (magnified |M2|, Cm, ηns, exempt-by-6.2.3).
#[allow(clippy::too_many_arguments)]
pub fn magnified_moment(
    m1: f64,
    m2: f64,
    nc: f64,
    lc: f64,
    i_radius: f64,
    h: f64,
    h0: f64,
    area: f64,
    mat: &Materials,
    c: &Coefficients,
) -> (f64, f64, f64, bool) {
    if nc <= 0.0 || m2 == 0.0 {
        return (m2.abs(), 1.0, 1.0, false);
    }
    let ratio = (m1 / m2).clamp(-1.0, 1.0);
    // §6.2.3 exemption: M1/M2 ≤ 0.9, axial ratio ≤ 0.9, lc/i ≤ 34−12·M1/M2.
    let axial_ratio = nc / (mat.fc * area);
    if ratio <= 0.9 && axial_ratio <= 0.9 && i_radius > 0.0 && lc / i_radius <= 34.0 - 12.0 * ratio
    {
        return (m2.abs(), 1.0, 1.0, true);
    }
    let cm = (c.cm_a + c.cm_b * ratio).max(c.cm_a);
    let e = m2.abs() / nc + ea(h, c);
    let zeta_c = (c.zeta_c_k * mat.fc * area / nc).min(1.0);
    let eta_ns = 1.0 + (lc / h).powi(2) * zeta_c / (c.eta_ns_den * e / h0);
    let mag = (cm * eta_ns).max(1.0);
    (mag * m2.abs(), cm, eta_ns, false)
}

// ── Shear / torsion capacities ───────────────────────────────────────────

/// Shear capacity Vcs (N) and λ used.  `nc` compression-positive.
#[allow(clippy::too_many_arguments)]
fn shear_capacity(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    c: &Coefficients,
    nc: f64,
    m_abs: f64,
    v_abs: f64,
    h0: f64,
) -> (f64, f64, f64) {
    // Circular: equivalent rectangle b = 1.76r, h0 = 1.6r (§6.3.15).
    let (b, h0e) = if sec.kind == ShapeKind::Circular {
        (1.76 * sec.h / 2.0, 1.6 * sec.h / 2.0)
    } else {
        (sec.b, h0)
    };
    let lambda_raw = if v_abs > 0.0 {
        m_abs / (v_abs * h0e)
    } else {
        3.0
    };
    let stirrup = mat.fyv * par.av_s * h0e;
    if nc > 0.0 {
        // §6.3.12 eccentric compression.
        let lambda = lambda_raw.clamp(1.0, 3.0);
        let n_cap = nc.min(0.3 * mat.fc * sec.area());
        let v =
            c.shear_conc_ecc / (lambda + 1.0) * mat.ft * b * h0e + stirrup + c.shear_n_comp * n_cap;
        (v, lambda, b)
    } else if nc < 0.0 {
        // §6.3.14 eccentric tension.
        let lambda = lambda_raw.clamp(1.5, 2.2);
        let v =
            c.shear_conc_ecc / (lambda + 1.0) * mat.ft * b * h0e + stirrup - c.shear_n_tens * (-nc);
        (v.max(stirrup).max(0.36 * mat.ft * b * h0e), lambda, b)
    } else {
        // §6.3.4 flexure.
        let (alpha_cv, lambda) = if par.concentrated_shear {
            let lambda = lambda_raw.clamp(1.5, 3.0);
            (c.shear_conc_ecc / (lambda + 1.0), lambda)
        } else {
            (c.alpha_cv_flex, lambda_raw)
        };
        (alpha_cv * mat.ft * b * h0e + stirrup, lambda, b)
    }
}

/// Required Av/s (mm²/mm) for shear demand `v` (design mode).
#[allow(clippy::too_many_arguments)]
fn shear_required_av_s(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    c: &Coefficients,
    nc: f64,
    m_abs: f64,
    v_abs: f64,
    h0: f64,
) -> f64 {
    let mut p0 = *par;
    p0.av_s = 0.0;
    let (v_conc, _, _) = shear_capacity(sec, mat, &p0, c, nc, m_abs, v_abs, h0);
    let h0e = if sec.kind == ShapeKind::Circular {
        1.6 * sec.h / 2.0
    } else {
        h0
    };
    ((v_abs - v_conc) / (mat.fyv * h0e)).max(0.0)
}

// ── Crack width / stiffness (§7.1.2, §7.2) ──────────────────────────────

/// ψ strain non-uniformity (§7.1.2-2), clamped [0.2, 1.0].
pub fn psi_crack(ftk: f64, rho_te: f64, sigma_s: f64, c: &Coefficients) -> f64 {
    if sigma_s <= 0.0 || rho_te <= 0.0 {
        return 0.2;
    }
    (c.crack_psi_a - c.crack_psi_b * ftk / (rho_te * sigma_s)).clamp(0.2, 1.0)
}

/// Short-term stiffness Bs (N·mm², §7.2.3-1) and ψ.
#[allow(clippy::too_many_arguments)]
pub fn short_term_stiffness(
    mat: &Materials,
    c: &Coefficients,
    as_t: f64,
    b: f64,
    h: f64,
    h0: f64,
    bf_t: f64,
    hf_t: f64,
    sigma_s: f64,
) -> (f64, f64) {
    let ate = 0.5 * b * h + (bf_t - b).max(0.0) * hf_t;
    let rho_te = if ate > 0.0 { as_t / ate } else { 0.0 };
    let psi = psi_crack(mat.ftk, rho_te.max(0.01), sigma_s, c);
    let alpha_e = mat.es / mat.ec;
    let rho = as_t / (b * h0);
    let gamma_f = (bf_t - b).max(0.0) * hf_t / (b * h0);
    let bs = mat.es * as_t * h0 * h0
        / (c.bs_a * psi + c.bs_b + c.bs_c * alpha_e * rho / (1.0 + c.bs_d * gamma_f));
    (bs, psi)
}

/// Long-term stiffness B (§7.2.2): B = Mk·Bs / (Mq(θ−1) + Mk).
pub fn long_term_stiffness(
    bs: f64,
    mk: f64,
    mq: f64,
    rho_c: f64,
    rho_t: f64,
    c: &Coefficients,
) -> (f64, f64) {
    let theta = if rho_t > 0.0 {
        c.theta_a - c.theta_b * (rho_c / rho_t).min(1.0)
    } else {
        c.theta_a
    };
    let b = if mk > 0.0 {
        mk * bs / (mq * (theta - 1.0) + mk)
    } else {
        bs / theta
    };
    (b, theta)
}

// ── Member check ─────────────────────────────────────────────────────────

/// Serviceability input (quasi-permanent / standard combinations).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ServiceForces {
    /// Quasi-permanent N (tension +), M (sagging +).
    pub nq: f64,
    pub mq: f64,
    /// Standard-combination |M| for the long-term stiffness (0 = mq).
    pub mk: f64,
    /// Elastic chord-relative mid deflection ratio |δ|/L from the
    /// analysis (scaled by Ec·Ig/B in the check); `None` = no
    /// deflection check.
    pub defl_ratio_elastic: Option<f64>,
}

/// Check one member.  `m_end` = (M1, M2) end moments for Cm·ηns with
/// the §6.2.4 sign convention (single curvature positive ratio); the
/// checked moment is the magnified |M2| when compression governs, the
/// position moment `f.m` otherwise.  Pass `f.m` already magnified and
/// `m_end = None` to skip magnification (tests / hand checks).
#[allow(clippy::too_many_arguments)]
pub fn check_member(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    f: &Forces,
    m_end: Option<(f64, f64)>,
    svc: Option<&ServiceForces>,
    c: &Coefficients,
) -> MemberResult {
    let mut warnings: Vec<&'static str> = Vec::new();
    let mut checks: Vec<Check> = Vec::new();
    let g0 = c.gamma0;
    let nc = -f.n * g0; // compression +
    let nt = f.n * g0;
    let area = sec.area();
    let (i_strong, i_weak) = sec.radii();
    let a_s_bot = par.a_s;
    let a_s_top = par.a_s_top;

    // Second-order magnification for eccentric compression (§6.2.4):
    // the design moment is Cm·ηns·M2 at the control section.
    let (m_design, cm, eta_ns) = match m_end {
        Some((m1, m2)) if nc > 0.0 => {
            let sagging = m2 >= 0.0;
            let h0 = sec.h - if sagging { a_s_bot } else { a_s_top };
            let (m, cm, eta, _) = magnified_moment(
                m1 * g0,
                m2 * g0,
                nc,
                par.l0x,
                i_strong,
                sec.h,
                h0,
                area,
                mat,
                c,
            );
            (m.copysign(m2), cm, eta)
        }
        _ => (f.m * g0, 1.0, 1.0),
    };
    let sagging = m_design >= 0.0;
    let (as_t, as_c, a_s, a_s_c) = if sagging {
        (par.as_bot, par.as_top, a_s_bot, a_s_top)
    } else {
        (par.as_top, par.as_bot, a_s_top, a_s_bot)
    };
    let h0 = sec.h - a_s;
    let o = Oriented::of(sec, sagging);
    let xb = xi_b(mat.fcu_k, mat.fy, mat.es, c);
    let mut required = Required::default();

    // ── Normal section ────────────────────────────────────────────────
    let m_abs = m_design.abs();
    let e0 = if nc != 0.0 { m_abs / nc.abs() } else { 0.0 };
    let small_ecc_tension = nt > 0.0 && e0 < sec.h / 2.0 - a_s && m_abs > 0.0;
    if nt > 0.0 && m_abs == 0.0 {
        // §6.2.22 axial tension.
        let cap = mat.fy * (par.as_bot + par.as_top);
        checks.push(Check {
            kind: CheckKind::AxialTension,
            ratio: if cap > 0.0 { nt / cap } else { f64::INFINITY },
            demand: nt,
            capacity: cap,
            detail: vec![
                ("N(kN)", nt / 1e3),
                ("As+As'(mm2)", par.as_bot + par.as_top),
            ],
        });
        required.as_bot = nt / mat.fy / 2.0;
        required.as_top = required.as_bot;
    } else if small_ecc_tension {
        // §6.2.23-1 small eccentric tension: both steels in tension.
        let e1 = (sec.h / 2.0 - a_s) - e0; // N to tension steel
        let e2 = (sec.h / 2.0 - a_s_c) + e0; // N to compression-side steel
        let lever = h0 - a_s_c;
        let cap1 = mat.fy_c * as_c * lever / e1.max(1.0);
        let cap2 = mat.fy * as_t * lever / e2.max(1.0);
        let cap = cap1.min(cap2);
        checks.push(Check {
            kind: CheckKind::EccentricTension,
            ratio: if cap > 0.0 { nt / cap } else { f64::INFINITY },
            demand: nt,
            capacity: cap,
            detail: vec![("e0(mm)", e0), ("N(kN)", nt / 1e3)],
        });
    } else {
        // Flexure / eccentric compression / large eccentric tension,
        // unified equilibrium about the tension steel.
        let sol = solve_normal(&o, mat, c, nc, as_t, as_c, a_s, a_s_c);
        let mut mu = sol.mu_about_as;
        if nc == 0.0 && as_c > 0.0 && sol.x < 2.0 * a_s_c {
            // §6.2.14 compression steel not yielded.
            mu = mu.min(mat.fy * as_t * (h0 - a_s_c));
        }
        let demand = if nc > 0.0 {
            m_abs + nc * (sec.h / 2.0 - a_s + ea(sec.h, c))
        } else if nt > 0.0 {
            m_abs + nt * (sec.h / 2.0 - a_s)
        } else {
            m_abs
        };
        let kind = if nt > 0.0 {
            CheckKind::EccentricTension
        } else if nc > 0.0 {
            CheckKind::EccentricCompression
        } else {
            CheckKind::Flexure
        };
        let mut ratio = if mu > 0.0 { demand / mu } else { f64::INFINITY };
        let mut detail = vec![
            ("x(mm)", sol.x),
            ("ξ", sol.xi),
            ("ξb", xb),
            ("M(kN·m)", m_abs / 1e6),
            ("Mu(kN·m)", mu / 1e6),
            ("Cm", cm),
            ("ηns", eta_ns),
        ];
        if sol.xi > xb && nc == 0.0 {
            warnings.push("over-reinforced flexure: ξ > ξb (§6.2.10-3); capacity by σs linearisation (§6.2.8)");
        }
        // §6.2.17-5 reverse check for small-eccentricity compression
        // with N > fc·b·h (form partial).
        if nc > mat.fc * sec.b * sec.h && sol.xi > xb {
            let ei = e0 + ea(sec.h, c);
            let e_rev = sec.h / 2.0 - a_s_c - (ei - 2.0 * ea(sec.h, c));
            if e_rev > 0.0 {
                let cap_rev = mat.fc * sec.b * sec.h * ((sec.h - a_s_c) - sec.h / 2.0)
                    + mat.fy_c * as_t * (sec.h - a_s_c - a_s);
                let r_rev = nc * e_rev / cap_rev.max(1.0);
                detail.push(("reverse ratio (§6.2.17-5)", r_rev));
                ratio = ratio.max(r_rev);
            }
        }
        checks.push(Check {
            kind,
            ratio,
            demand,
            capacity: mu,
            detail,
        });
        // Design mode: required tension steel (symmetric or As' given).
        if par.design_mode {
            let solve_as = |as_t_try: f64| -> f64 {
                let (at, ac) = if par.symmetric {
                    (as_t_try, as_t_try)
                } else {
                    (as_t_try, as_c)
                };
                let s = solve_normal(&o, mat, c, nc, at, ac, a_s, a_s_c);
                if s.mu_about_as > 0.0 {
                    demand / s.mu_about_as
                } else {
                    f64::INFINITY
                }
            };
            let hi_max = 0.08 * sec.b * sec.h;
            if solve_as(0.0) <= 1.0 {
                required.as_bot = 0.0;
                required.as_top = 0.0;
            } else if solve_as(hi_max) > 1.0 {
                required.insufficient = true;
                if sagging {
                    required.as_bot = hi_max;
                    required.as_top = if par.symmetric { hi_max } else { as_c };
                } else {
                    required.as_top = hi_max;
                    required.as_bot = if par.symmetric { hi_max } else { as_c };
                }
            } else {
                let (mut lo, mut hi) = (0.0, hi_max);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if solve_as(mid) > 1.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let req = 0.5 * (lo + hi);
                if sagging {
                    required.as_bot = req;
                    required.as_top = if par.symmetric { req } else { as_c };
                } else {
                    required.as_top = req;
                    required.as_bot = if par.symmetric { req } else { as_c };
                }
            }
        }
    }

    // ── Axial compression with stability (§6.2.15) ────────────────────
    if nc > 0.0 {
        let lam_x = if i_strong > 0.0 {
            par.l0x / i_strong
        } else {
            0.0
        };
        let lam_y = if i_weak > 0.0 { par.l0y / i_weak } else { 0.0 };
        let phi = phi_stability(lam_x).min(phi_stability(lam_y));
        let as_tot = par.as_bot + par.as_top;
        let a_conc = if as_tot / area > 0.03 {
            area - as_tot
        } else {
            area
        };
        let cap = c.axial_comp_factor * phi * (mat.fc * a_conc + mat.fy_c * as_tot);
        checks.push(Check {
            kind: CheckKind::AxialCompression,
            ratio: nc / cap.max(1.0),
            demand: nc,
            capacity: cap,
            detail: vec![
                ("φ", phi),
                ("l0/i x", lam_x),
                ("l0/i y", lam_y),
                ("N(kN)", nc / 1e3),
            ],
        });
        if par.design_mode {
            let need = (nc / (c.axial_comp_factor * phi) - mat.fc * area) / mat.fy_c;
            let half = (need / 2.0).max(0.0);
            required.as_bot = required.as_bot.max(half);
            required.as_top = required.as_top.max(half);
        }
    }

    // ── Shear (§6.3) ──────────────────────────────────────────────────
    let v_abs = f.v.abs() * g0;
    if v_abs > 0.0 {
        let (v_cap, lambda, b_eff) = shear_capacity(sec, mat, par, c, nc, m_abs, v_abs, h0);
        checks.push(Check {
            kind: CheckKind::Shear,
            ratio: v_abs / v_cap.max(1.0),
            demand: v_abs,
            capacity: v_cap,
            detail: vec![
                ("V(kN)", v_abs / 1e3),
                ("λ", lambda),
                ("Av/s(mm2/mm)", par.av_s),
            ],
        });
        // Section limit (§6.3.1).
        let hw = sec.hw(h0);
        let h0e = if sec.kind == ShapeKind::Circular {
            1.6 * sec.h / 2.0
        } else {
            h0
        };
        let k_sec = if hw / b_eff <= 4.0 {
            c.shear_section_4
        } else if hw / b_eff >= 6.0 {
            c.shear_section_6
        } else {
            c.shear_section_4 + (c.shear_section_6 - c.shear_section_4) * (hw / b_eff - 4.0) / 2.0
        };
        let v_lim = k_sec * beta_c(mat.fcu_k) * mat.fc * b_eff * h0e;
        checks.push(Check {
            kind: CheckKind::ShearSection,
            ratio: v_abs / v_lim.max(1.0),
            demand: v_abs,
            capacity: v_lim,
            detail: vec![("hw/b", hw / b_eff), ("βc", beta_c(mat.fcu_k))],
        });
        if par.design_mode {
            required.av_s = shear_required_av_s(sec, mat, par, c, nc, m_abs, v_abs, h0);
        }
    }

    // ── Torsion (§6.4.4 pure torsion + §6.4.1 section limit) ─────────
    let t_abs = f.t.abs() * g0;
    if t_abs > 0.0 {
        if sec.kind == ShapeKind::Circular {
            warnings.push("circular-section torsion not modelled (deferred)");
        } else {
            let wt = sec.wt();
            let bcor = (sec.b - 2.0 * par.cover).max(1.0);
            let hcor = (sec.h - 2.0 * par.cover).max(1.0);
            let acor = bcor * hcor;
            let ucor = 2.0 * (bcor + hcor);
            let astl = if par.astl > 0.0 {
                par.astl
            } else {
                par.as_bot + par.as_top
            };
            let zeta = if par.ast1_s > 0.0 {
                (mat.fy * astl / (mat.fyv * par.ast1_s * ucor)).clamp(c.zeta_min, c.zeta_max)
            } else {
                c.zeta_min
            };
            let t_cap = c.torsion_conc * mat.ft * wt
                + c.torsion_steel * zeta.sqrt() * mat.fyv * par.ast1_s * acor;
            // §6.4.1 section limit (form partial): V/(b·h0)+T/(0.8Wt).
            let hw = sec.hw(h0);
            let k_sec = if hw / sec.b <= 4.0 {
                c.shear_section_4
            } else if hw / sec.b >= 6.0 {
                c.shear_section_6
            } else {
                c.shear_section_4
                    + (c.shear_section_6 - c.shear_section_4) * (hw / sec.b - 4.0) / 2.0
            };
            let stress = v_abs / (sec.b * h0) + t_abs / (0.8 * wt);
            let stress_lim = k_sec * beta_c(mat.fcu_k) * mat.fc;
            let ratio = (t_abs / t_cap.max(1.0)).max(stress / stress_lim.max(1e-9));
            checks.push(Check {
                kind: CheckKind::Torsion,
                ratio,
                demand: t_abs,
                capacity: t_cap,
                detail: vec![
                    ("T(kN·m)", t_abs / 1e6),
                    ("Wt(mm3)", wt),
                    ("ζ", zeta),
                    ("section stress ratio", stress / stress_lim),
                ],
            });
            warnings.push("shear–torsion interaction βt (§6.4.8) not modelled; pure torsion + section limit only");
        }
    }

    // ── Crack width (§7.1.2) and deflection (§7.2) ────────────────────
    if let Some(s) = svc {
        let sag = s.mq >= 0.0;
        let (as_tq, as_cq, a_sq) = if sag {
            (par.as_bot, par.as_top, a_s_bot)
        } else {
            (par.as_top, par.as_bot, a_s_top)
        };
        let h0q = sec.h - a_sq;
        let oq = Oriented::of(sec, sag);
        let mq = s.mq.abs();
        let nq_c = -s.nq;
        // Steel stress σs (partial forms for eccentric members).
        let (sigma_s, alpha_cr) = if mq == 0.0 && s.nq > 0.0 {
            (
                s.nq / (par.as_bot + par.as_top).max(1.0),
                c.crack_alpha_axial,
            )
        } else if nq_c > 0.0 {
            // Eccentric compression: σs = Nq(e−z)/(As·z).
            let e0q = mq / nq_c;
            if e0q / h0q <= 0.55 {
                (0.0, c.crack_alpha_flex) // §7.1.2 note: no check needed
            } else {
                let gamma_f = (oq.bf_t - oq.b).max(0.0) * oq.hf_t / (oq.b * h0q);
                let e = e0q + sec.h / 2.0 - a_sq;
                let z = (0.87 - 0.12 * (1.0 - gamma_f) * (h0q / e).powi(2)) * h0q;
                (
                    (nq_c * (e - z) / (as_tq.max(1.0) * z.max(1.0))).max(0.0),
                    c.crack_alpha_flex,
                )
            }
        } else if s.nq > 0.0 {
            // Eccentric tension (approx: flexure stress + axial share).
            (
                mq / (0.87 * h0q * as_tq.max(1.0)) + s.nq / (par.as_bot + par.as_top).max(1.0),
                c.crack_alpha_ecc_tens,
            )
        } else {
            (mq / (0.87 * h0q * as_tq.max(1.0)), c.crack_alpha_flex)
        };
        if sigma_s > 0.0 && as_tq > 0.0 {
            let ate = 0.5 * oq.b * sec.h + (oq.bf_t - oq.b).max(0.0) * oq.hf_t;
            let rho_te = (as_tq / ate.max(1.0)).max(0.01);
            let psi = psi_crack(mat.ftk, rho_te, sigma_s, c);
            let nu = if mat.plain_bar { 0.7 } else { 1.0 };
            let deq = par.bar_dia / nu;
            let cs = par.cover.clamp(20.0, 65.0);
            let w = alpha_cr * psi * sigma_s / mat.es * (1.9 * cs + 0.08 * deq / rho_te);
            checks.push(Check {
                kind: CheckKind::CrackWidth,
                ratio: w / c.w_lim,
                demand: w,
                capacity: c.w_lim,
                detail: vec![
                    ("wmax(mm)", w),
                    ("σs(MPa)", sigma_s),
                    ("ψ", psi),
                    ("ρte", rho_te),
                    ("Mq(kN·m)", mq / 1e6),
                ],
            });
        }
        if let Some(dr) = s.defl_ratio_elastic {
            // Scale the elastic (Ec·Ig) deflection by Ec·Ig/B.
            let (bs, psi) = short_term_stiffness(
                mat,
                c,
                as_tq,
                oq.b,
                sec.h,
                h0q,
                oq.bf_t,
                oq.hf_t,
                mq / (0.87 * h0q * as_tq.max(1.0)),
            );
            let mk = if s.mk > 0.0 { s.mk } else { mq };
            let rho_t = as_tq / (oq.b * h0q);
            let rho_c = as_cq / (oq.b * h0q);
            let (b_long, theta) = long_term_stiffness(bs, mk, mq, rho_c, rho_t, c);
            let ig = oq.b * sec.h.powi(3) / 12.0
                + (oq.bf_c - oq.b).max(0.0) * oq.hf_c * (sec.h / 2.0 - oq.hf_c / 2.0).powi(2)
                + (oq.bf_t - oq.b).max(0.0) * oq.hf_t * (sec.h / 2.0 - oq.hf_t / 2.0).powi(2);
            let scale = if b_long > 0.0 {
                (mat.ec * ig / b_long).max(1.0)
            } else {
                1.0
            };
            let dr_long = dr * scale;
            checks.push(Check {
                kind: CheckKind::Deflection,
                ratio: dr_long * c.defl_limit_den,
                demand: dr_long,
                capacity: 1.0 / c.defl_limit_den,
                detail: vec![
                    ("|δ|/L", dr_long),
                    ("Bs(kN·m2)", bs / 1e9),
                    ("B(kN·m2)", b_long / 1e9),
                    ("θ", theta),
                    ("ψ", psi),
                    ("stiffness scale", scale),
                ],
            });
        }
    }

    // ── Minimum reinforcement (§8.5.1) ────────────────────────────────
    {
        let rho_min_t = c.rho_min_tens_base.max(c.rho_min_tens_k * mat.ft / mat.fy);
        let a_ref = area - (sec.bf_top - sec.b).max(0.0) * sec.hf_top;
        let mut ratios: Vec<(&'static str, f64)> = Vec::new();
        if nc <= 0.0 {
            // Flexure / tension: tension side (both sides for tension).
            ratios.push(("tension side", rho_min_t * a_ref / as_t.max(1.0)));
            if nt > 0.0 {
                ratios.push(("other side", rho_min_t * area / as_c.max(1.0)));
            }
        } else {
            let total_min = if mat.fy <= 300.0 {
                c.rho_min_comp_total_300
            } else if mat.fy <= 400.0 {
                c.rho_min_comp_total_400
            } else {
                c.rho_min_comp_total_500
            };
            let total_min = if mat.fcu_k > 60.0 {
                total_min + 0.001
            } else {
                total_min
            };
            ratios.push((
                "compression total",
                total_min * area / (par.as_bot + par.as_top).max(1.0),
            ));
            ratios.push((
                "compression side",
                c.rho_min_comp_side * area / as_t.min(as_c).max(1.0),
            ));
            ratios.push((
                "compression maximum",
                (par.as_bot + par.as_top) / (c.rho_max_comp * area),
            ));
        }
        // Stirrup minimum ratio (when shear is present).
        if v_abs > 0.0 {
            let rho_sv = par.av_s / sec.b;
            let rho_sv_min = c.rho_sv_min_k * mat.ft / mat.fyv;
            ratios.push(("stirrup", rho_sv_min / rho_sv.max(1e-9)));
        }
        let (gov_name, gov) = ratios
            .iter()
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(n, r)| (*n, *r))
            .unwrap_or(("", 0.0));
        let _ = gov_name;
        checks.push(Check {
            kind: CheckKind::MinReinforcement,
            ratio: gov,
            demand: gov,
            capacity: 1.0,
            detail: vec![
                ("ρmin tension", rho_min_t),
                ("As(mm2)", as_t),
                ("As'(mm2)", as_c),
            ],
        });
        if par.design_mode {
            let min_as = rho_min_t * a_ref;
            if sagging {
                required.as_bot = required.as_bot.max(min_as);
            } else {
                required.as_top = required.as_top.max(min_as);
            }
            if v_abs > 0.0 {
                required.av_s = required.av_s.max(c.rho_sv_min_k * mat.ft / mat.fyv * sec.b);
            }
        }
    }

    // ── Detailing: cover / slenderness ────────────────────────────────
    {
        let b_min = sec.b.min(sec.h);
        let lam_b = par.l0x.max(par.l0y) / b_min;
        let r_cover = c.cover_min / par.cover.max(1.0);
        let r_lam = if nc > 0.0 {
            lam_b / c.lambda_limit_l0b
        } else {
            0.0
        };
        checks.push(Check {
            kind: CheckKind::Detailing,
            ratio: r_cover.max(r_lam),
            demand: r_cover.max(r_lam),
            capacity: 1.0,
            detail: vec![
                ("cover(mm)", par.cover),
                ("cover min(mm)", c.cover_min),
                ("l0/b", lam_b),
            ],
        });
    }

    MemberResult {
        checks,
        warnings,
        required,
    }
}

// ── Biaxial eccentric compression (§6.2.21 contour, partial) ─────────────

/// Uniaxial moment capacity about the section centroid (N·mm,
/// magnitude) at compression-positive axial force `nc`, for bending
/// in the plane of depth `sec.h`.  `m_sign` selects the tension
/// face.  Partial: same equilibrium as [`check_member`].
#[allow(clippy::too_many_arguments)]
fn moment_capacity_centroid(
    sec: &Section,
    mat: &Materials,
    c: &Coefficients,
    nc: f64,
    as_bot: f64,
    as_top: f64,
    a_s: f64,
    a_s_top: f64,
    m_sign: f64,
) -> f64 {
    let sagging = m_sign >= 0.0;
    let (as_t, as_c, a_t, a_c) = if sagging {
        (as_bot, as_top, a_s, a_s_top)
    } else {
        (as_top, as_bot, a_s_top, a_s)
    };
    let o = Oriented::of(sec, sagging);
    let sol = solve_normal(&o, mat, c, nc, as_t, as_c, a_t, a_c);
    let h0 = sec.h - a_t;
    (sol.mu_about_as - nc * (h0 - sec.h / 2.0)).max(0.0)
}

/// Biaxial eccentric-compression contour check (§6.2.21 style,
/// partial): (Mx/Mux)^α + (My/Muy)^α ≤ 1 with α =
/// [`Coefficients::biaxial_alpha`].  `mx` is the strong-axis moment
/// (sagging +), `my` the weak-axis moment (sign selects the side
/// face), `nc` compression-positive axial force (N), `as_side` the
/// longitudinal area on each side face for weak-axis bending
/// (mm²; the caller passes the mean of As/As' when unknown —
/// partial).  Demands include the additional eccentricity ea on
/// each axis; second-order magnification is the caller's job.
/// Returns `None` for non-compression axial force.
#[allow(clippy::too_many_arguments)]
pub fn biaxial_check(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    nc: f64,
    mx: f64,
    my: f64,
    as_side: f64,
    c: &Coefficients,
) -> Option<Check> {
    if nc <= 0.0 {
        return None;
    }
    let mux = moment_capacity_centroid(
        sec,
        mat,
        c,
        nc,
        par.as_bot,
        par.as_top,
        par.a_s,
        par.a_s_top,
        mx,
    );
    // Weak axis: depth = sec.b, width = sec.h (rectangularised for
    // T/I sections — partial); circular sections are unchanged.
    let weak = if sec.kind == ShapeKind::Circular {
        *sec
    } else {
        Section::rect(sec.h, sec.b)
    };
    let a_side = par.a_s.min(par.a_s_top);
    let muy = moment_capacity_centroid(&weak, mat, c, nc, as_side, as_side, a_side, a_side, my);
    let dx = mx.abs() + nc * ea(sec.h, c);
    let dy = my.abs() + nc * ea(sec.b, c);
    let alpha = c.biaxial_alpha.max(0.1);
    let rx = if mux > 0.0 { dx / mux } else { f64::INFINITY };
    let ry = if muy > 0.0 { dy / muy } else { f64::INFINITY };
    let ratio = rx.powf(alpha) + ry.powf(alpha);
    Some(Check {
        kind: CheckKind::BiaxialCompression,
        ratio,
        demand: ratio,
        capacity: 1.0,
        detail: vec![
            ("Mx/Mux", rx),
            ("My/Muy", ry),
            ("α", alpha),
            ("Mux(kN·m)", mux / 1e6),
            ("Muy(kN·m)", muy / 1e6),
            ("N(kN)", nc / 1e3),
        ],
    })
}

#[cfg(test)]
#[path = "gb50010_tests.rs"]
mod tests;
