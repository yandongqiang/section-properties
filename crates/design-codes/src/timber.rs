//! Timber member checks to GB 50005-2017 and EN 1995-1-1 (Eurocode 5)
//! (Civil NX *Design › Timber Design*, legacy-rewrite round 4, 2026-12;
//! the legacy-main implementation was reference only for scope).
//!
//! Pure functions on one member section and one set of internal forces
//! (units mm, N, MPa, N·mm; axes named by strength as in
//! [`crate::steel_member`]: major = strong axis, member-local y bending).
//! Sections are solid rectangular or round; other shapes are checked on
//! their gross properties with a warning (partial).
//!
//! Verification status (checked 2026-12-13; both standards paywalled):
//! EN 338:2016 softwood class values **verified** against the published
//! table, hardwood classes / kmod / kdef / §6.1–§6.3 formulas
//! **verified-secondary**; GB 50005 A-group grade values
//! **verified-secondary** (provincial standard reproducing Table
//! 4.3.1-3), while the 2017 φ a/b coefficients, φl constants, combined
//! compression+bending φm form and adjustment factors are **partial**
//! (adapted forms, labelled in GUI/report; φ defaults to the
//! conservative GB 50005-2003 segmented form).  Every code value is
//! GUI-editable with its default shown ([`GbCoefficients::provenance`],
//! [`Ec5Coefficients::provenance`]).
//!
//! Scope GB 50005: axial tension / compression strength, compression
//! stability (φ), bending strength and lateral stability (φl, solid
//! rectangular), shear, combined tension/compression + bending,
//! slenderness limits, deflection limit.  Scope EN 1995-1-1: tension /
//! compression / bending / shear (§6.1, kh size factor, kcr), column
//! buckling kc (§6.3.2), beam lateral stability kcrit (§6.3.3),
//! combined axial + bending (§6.2.3/6.2.4 cross-section, §6.3.2
//! member), deflection with creep factor.  Not modelled: notches and
//! holes beyond a net-area ratio, tapered / curved / pitched beams
//! (§6.4), connections (EN 1995-1-1 §8, GB 50005 Ch. 6), fire, fatigue,
//! vibration (§7.3), glued-laminated special values beyond the βc /
//! kmod rows selected by the user.

use crate::steel_member::{MemberCheck, MemberCheckResult, MemberForces};
use crate::time_dependent::{ParamInfo, VerificationStatus};

// ── Shared section ───────────────────────────────────────────────────────

/// Solid timber section in mm units, major/minor axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimberSection {
    /// Width (minor-axis depth) b, mm.
    pub b: f64,
    /// Depth (major-axis depth) h, mm.
    pub h: f64,
    pub a: f64,
    pub a_net: f64,
    pub i_major: f64,
    pub i_minor: f64,
    pub s_major: f64,
    pub s_minor: f64,
    /// Round section (log / pole).
    pub round: bool,
}

impl TimberSection {
    pub fn r_major(&self) -> f64 {
        (self.i_major / self.a).sqrt()
    }
    pub fn r_minor(&self) -> f64 {
        (self.i_minor / self.a).sqrt()
    }
}

/// Effective lengths (mm) and per-member overrides.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimberParams {
    /// Buckling length, major-axis bending plane (deflection in the
    /// minor direction is governed by l0_minor; naming follows the
    /// steel rounds: l0_major pairs with r_major).
    pub l0_major: f64,
    pub l0_minor: f64,
    /// Lateral unbraced length for beam stability (mm).
    pub lb: f64,
    /// Member length (mm), for slenderness / deflection.
    pub length: f64,
    /// Slenderness limit override; 0 = coefficient default by kind.
    pub lambda_limit: f64,
    /// GB material category for Table 5.1.4; None = auto from grade.
    pub gb_category: Option<GbMaterialCategory>,
    /// GB §5.1.3 notch kind: 0 none, 1 not at edge (A0 = 0.9A),
    /// 2 edge symmetric (A0 = An), 3 edge asymmetric (A0 = An,
    /// eccentric compression).
    pub notch: u8,
}

fn check(
    kind: &'static str,
    label: &'static str,
    clause: &'static str,
    group: u8,
    demand: f64,
    capacity: f64,
    detail: Vec<(&'static str, f64)>,
) -> MemberCheck {
    MemberCheck::new(kind, label, clause, group, demand, capacity, detail)
}

// ── GB 50005-2017 ────────────────────────────────────────────────────────

/// One GB 50005 timber grade: design values (MPa) and E (MPa).
/// TC = coniferous （针叶）, TB = broadleaf （阔叶） A-group values;
/// glued-laminated grades (TCYD/TCYF/TCT) and TC B-group values are
/// not tabulated here (partial — see module docs).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbTimberGrade {
    pub name: &'static str,
    pub fm: f64,
    pub fc: f64,
    pub ft: f64,
    pub fv: f64,
    pub e: f64,
    pub status: VerificationStatus,
}

const fn gg(name: &'static str, fm: f64, fc: f64, ft: f64, fv: f64, e: f64) -> GbTimberGrade {
    GbTimberGrade {
        name,
        fm,
        fc,
        ft,
        fv,
        e,
        status: VerificationStatus::VerifiedSecondary,
    }
}

/// GB 50005-2017 Table 4.3.1-3 design values, A group
/// (verified-secondary via a provincial standard reproducing the table).
pub const GB_GRADES: &[GbTimberGrade] = &[
    gg("TC11", 11.0, 10.0, 7.5, 1.4, 9_000.0),
    gg("TC13", 13.0, 12.0, 8.5, 1.5, 10_000.0),
    gg("TC15", 15.0, 13.0, 9.0, 1.6, 10_000.0),
    gg("TC17", 17.0, 16.0, 10.0, 1.7, 10_000.0),
    gg("TB11", 11.0, 10.0, 8.0, 1.3, 7_000.0),
    gg("TB13", 13.0, 12.0, 9.0, 1.4, 8_000.0),
    gg("TB15", 15.0, 14.0, 10.0, 2.0, 10_000.0),
    gg("TB17", 17.0, 16.0, 11.0, 2.4, 11_000.0),
    gg("TB20", 20.0, 18.0, 12.0, 2.8, 12_000.0),
];

/// GB 50005-2017 Table 5.1.4 material category （构件材料）.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GbMaterialCategory {
    /// 方木原木 TC15、TC17、TB20.
    SawnLogHigh,
    /// 方木原木 TC11、TC13、TB11、TB13、TB15、TB17.
    SawnLogLow,
    /// 规格材、进口方木和进口结构材.
    DimensionImport,
    /// 胶合木.
    Glulam,
}

impl GbMaterialCategory {
    pub const ALL: [GbMaterialCategory; 4] = [
        GbMaterialCategory::SawnLogHigh,
        GbMaterialCategory::SawnLogLow,
        GbMaterialCategory::DimensionImport,
        GbMaterialCategory::Glulam,
    ];
    pub fn label(self) -> &'static str {
        match self {
            GbMaterialCategory::SawnLogHigh => "Sawn/log TC15, TC17, TB20",
            GbMaterialCategory::SawnLogLow => "Sawn/log TC11, TC13, TB11-TB17",
            GbMaterialCategory::DimensionImport => "Dimension / imported timber",
            GbMaterialCategory::Glulam => "Glued laminated timber",
        }
    }
    pub fn from_u8(v: u8) -> Option<GbMaterialCategory> {
        GbMaterialCategory::ALL
            .get((v as usize).checked_sub(1)?)
            .copied()
    }
    /// Table 5.1.4 row: (ac, bc, cc, β, Ek/fck).  Ek/fck is None for
    /// dimension/import and glulam (Appendix E — not yet verified).
    pub fn table_5_1_4(self) -> (f64, f64, f64, f64, Option<f64>) {
        match self {
            GbMaterialCategory::SawnLogHigh => (0.92, 1.96, 4.13, 1.00, Some(330.0)),
            GbMaterialCategory::SawnLogLow => (0.95, 1.43, 5.28, 1.00, Some(300.0)),
            GbMaterialCategory::DimensionImport => (0.88, 2.44, 3.68, 1.03, None),
            GbMaterialCategory::Glulam => (0.91, 3.69, 3.45, 1.05, None),
        }
    }
}

/// Material category auto-selected from a GB grade name (Table 5.1.4
/// sawn/log groups); unknown grades fall back to the low group.
pub fn gb_category_for_grade(name: &str) -> GbMaterialCategory {
    match name {
        "TC15" | "TC17" | "TB20" => GbMaterialCategory::SawnLogHigh,
        _ => GbMaterialCategory::SawnLogLow,
    }
}

/// GB 50005-2017 Table 5.1.5 length factor kl by buckling mode
/// (six modes as printed, p.33).
pub const GB_KL_PRESETS: [f64; 6] = [0.65, 0.8, 1.2, 1.0, 2.1, 2.4];

/// §5.1.3 notch area ratio A0/A: 0 none → 1, 1 notch not at edge →
/// 0.9, 2/3 edge notch (symmetric/asymmetric) → An/A = net_ratio.
/// Bolt holes may be ignored for stability (item 5).
pub fn gb_notch_a0_ratio(notch: u8, net_ratio: f64) -> f64 {
    match notch {
        1 => 0.9,
        2 | 3 => net_ratio,
        _ => 1.0,
    }
}

pub fn gb_grade(name: &str) -> Option<&'static GbTimberGrade> {
    GB_GRADES.iter().find(|g| g.name == name)
}

/// GB 50005 editable coefficients / adjustment factors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbCoefficients {
    /// Strength adjustment for permanent-load-dominated design
    /// （恒载 adjustment, Table 4.3.2 style); 1.0 = not applied.
    pub adj_permanent: f64,
    /// Strength adjustment for outdoor / wet service; 1.0 = dry indoor.
    pub adj_environment: f64,
    /// Strength adjustment for short-term / construction loads;
    /// 1.0 = normal duration.
    pub adj_duration: f64,
    /// φ formula knee slenderness (λ ≤ knee: 1/(1+(λ/80)²)).
    pub phi_knee: f64,
    /// φ formula denominator constant (80).
    pub phi_den: f64,
    /// φ formula numerator for λ > knee (3000/λ²).
    pub phi_num: f64,
    /// φ formula form: 1 = GB 50005-2017 §5.1.4 (default, verified);
    /// 0 = GB 50005-2003 segmented form (comparison).
    pub phi_form: f64,
    /// Table 5.1.4 coefficient overrides; 0 = table value of the
    /// member's material category.
    pub phi_ac: f64,
    pub phi_bc: f64,
    pub phi_cc: f64,
    /// Shear-deformation factor β override; 0 = table value.
    pub phi_beta: f64,
    /// Ek/fck override; 0 = table value (规格材/胶合木: Appendix E,
    /// default 300 here — partial for that ratio only).
    pub phi_ek_fck: f64,
    /// φl constants (adapted form, partial): λm = phi_l_m·√(1.05E/fm),
    /// φl = phi_l_a·E/(λB²fm) above λm, 1/(1+λB²fm/(phi_l_b·E)) below.
    pub phi_l_m: f64,
    pub phi_l_a: f64,
    pub phi_l_b: f64,
    /// Initial eccentricity ratio e0 = e0_ratio × h in combined
    /// compression+bending when the moment eccentricity is unknown.
    pub e0_ratio: f64,
    /// Slenderness limit, compression members.
    pub lambda_limit_comp: f64,
    /// Slenderness limit, tension members.
    pub lambda_limit_tens: f64,
    /// Deflection limit denominator L/n.
    pub defl_limit_den: f64,
}

impl Default for GbCoefficients {
    fn default() -> Self {
        Self {
            adj_permanent: 1.0,
            adj_environment: 1.0,
            adj_duration: 1.0,
            phi_knee: 75.0,
            phi_den: 80.0,
            phi_num: 3000.0,
            phi_form: 1.0,
            phi_ac: 0.0,
            phi_bc: 0.0,
            phi_cc: 0.0,
            phi_beta: 0.0,
            phi_ek_fck: 0.0,
            phi_l_m: 0.9,
            phi_l_a: 0.74,
            phi_l_b: 5.15,
            e0_ratio: 0.05,
            lambda_limit_comp: 120.0,
            lambda_limit_tens: 200.0,
            defl_limit_den: 250.0,
        }
    }
}

impl GbCoefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = GbCoefficients::default();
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
                "adj_permanent",
                "恒载调整系数",
                "",
                d.adj_permanent,
                Partial,
                "GB 50005-2017 §4.3 adjustment factors (0.8 when permanent load dominates; default 1.0 = not applied)",
            ),
            p(
                "adj_environment",
                "使用环境调整系数",
                "",
                d.adj_environment,
                Partial,
                "GB 50005-2017 §4.3 (0.9 outdoor / wet; default 1.0 = dry indoor)",
            ),
            p(
                "adj_duration",
                "荷载持续时间调整系数",
                "",
                d.adj_duration,
                Partial,
                "GB 50005-2017 §4.3 (1.2 construction / short-term; default 1.0)",
            ),
            p(
                "phi_knee",
                "φ 公式分界长细比（2003 形式）",
                "",
                d.phi_knee,
                VerifiedSecondary,
                "GB 50005-2003 §5.1.4 (TC17/TC15/TB20 group; other grades 91)",
            ),
            p(
                "phi_den",
                "φ 公式常数 (λ/80)",
                "",
                d.phi_den,
                VerifiedSecondary,
                "GB 50005-2003 φ = 1/(1+(λ/80)²) for λ ≤ 75",
            ),
            p(
                "phi_num",
                "φ 公式常数 (3000/λ²)",
                "",
                d.phi_num,
                VerifiedSecondary,
                "GB 50005-2003 φ = 3000/λ² for λ > 75",
            ),
            p(
                "phi_form",
                "φ 公式形式（1=2017 §5.1.4，0=2003分段）",
                "",
                d.phi_form,
                Verified,
                "GB 50005-2017 §5.1.4 formulas 5.1.4-1…-4 (printed standard pp.32–33)",
            ),
            p(
                "phi_ac",
                "φ 系数 ac 覆盖（0=表5.1.4）",
                "",
                d.phi_ac,
                Verified,
                "GB 50005-2017 Table 5.1.4 by material category",
            ),
            p(
                "phi_bc",
                "φ 系数 bc 覆盖（0=表5.1.4）",
                "",
                d.phi_bc,
                Verified,
                "GB 50005-2017 Table 5.1.4 by material category",
            ),
            p(
                "phi_cc",
                "φ 系数 cc 覆盖（0=表5.1.4）",
                "",
                d.phi_cc,
                Verified,
                "GB 50005-2017 Table 5.1.4 by material category",
            ),
            p(
                "phi_beta",
                "剪切变形相关系数 β 覆盖（0=表5.1.4）",
                "",
                d.phi_beta,
                Verified,
                "GB 50005-2017 Table 5.1.4 (1.00 sawn/log, 1.03 dimension/import, 1.05 glulam)",
            ),
            p(
                "phi_ek_fck",
                "Ek/fck 覆盖（0=表5.1.4）",
                "",
                d.phi_ek_fck,
                Partial,
                "GB 50005-2017 Table 5.1.4: 330 (TC15/TC17/TB20), 300 (other sawn/log); dimension/import and glulam per Appendix E (default 300, partial)",
            ),
            p(
                "phi_l_m",
                "φl 分界系数",
                "",
                d.phi_l_m,
                Partial,
                "Beam lateral stability, adapted form — verify against GB 50005-2017 §5.2",
            ),
            p(
                "phi_l_a",
                "φl 系数（λB>λm）",
                "",
                d.phi_l_a,
                Partial,
                "Beam lateral stability, adapted form",
            ),
            p(
                "phi_l_b",
                "φl 系数（λB≤λm）",
                "",
                d.phi_l_b,
                Partial,
                "Beam lateral stability, adapted form",
            ),
            p(
                "e0_ratio",
                "压弯初始偏心距比 e0/h",
                "",
                d.e0_ratio,
                Partial,
                "GB 50005 combined compression+bending (e0 = 0.05h when unknown)",
            ),
            p(
                "lambda_limit_comp",
                "受压构件长细比限值",
                "",
                d.lambda_limit_comp,
                VerifiedSecondary,
                "GB 50005 slenderness limits: main compression members 120, general 150",
            ),
            p(
                "lambda_limit_tens",
                "受拉/支撑构件长细比限值",
                "",
                d.lambda_limit_tens,
                Partial,
                "GB 50005 slenderness limits (bracing 200; tension limit user value)",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n",
                "",
                d.defl_limit_den,
                Partial,
                "GB 50005 deflection limits (floor beams L/250 default; user value)",
            ),
        ]
    }

    /// Product of the adjustment factors.
    pub fn adjustment(&self) -> f64 {
        self.adj_permanent * self.adj_environment * self.adj_duration
    }
}

/// GB axial-compression stability coefficient φ(λ).
/// Default form 1: GB 50005-2017 §5.1.4 (verified, printed standard
/// pp.32–33): λc = cc·√(β·Ek/fck) (5.1.4-1); λ > λc:
/// φ = ac·π²·β·Ek/(λ²·fck) (5.1.4-3); λ ≤ λc:
/// φ = 1/(1 + λ²·fck/(bc·π²·β·Ek)) (5.1.4-4), with Table 5.1.4
/// coefficients of `category` (coefficient overrides in `c` win when
/// > 0; Ek/fck defaults to 300 where Appendix E applies — partial).
/// Form 0: GB 50005-2003 segmented form, kept for comparison.
pub fn gb_phi(lambda: f64, category: GbMaterialCategory, c: &GbCoefficients) -> f64 {
    if c.phi_form < 0.5 {
        return if lambda <= c.phi_knee {
            1.0 / (1.0 + (lambda / c.phi_den).powi(2))
        } else {
            c.phi_num / (lambda * lambda)
        };
    }
    let (ac, bc, cc, beta, ratio) = gb_phi_coefficients(category, c);
    let lam_c = cc * (beta * ratio).sqrt();
    let pi2 = std::f64::consts::PI.powi(2);
    if lambda > lam_c {
        (ac * pi2 * beta * ratio / (lambda * lambda)).min(1.0)
    } else {
        1.0 / (1.0 + lambda * lambda / (bc * pi2 * beta * ratio))
    }
}

/// Resolved §5.1.4 coefficients (ac, bc, cc, β, Ek/fck): Table 5.1.4
/// row with user overrides applied.
pub fn gb_phi_coefficients(
    category: GbMaterialCategory,
    c: &GbCoefficients,
) -> (f64, f64, f64, f64, f64) {
    let (ac, bc, cc, beta, ratio) = category.table_5_1_4();
    let pick = |over: f64, table: f64| if over > 0.0 { over } else { table };
    (
        pick(c.phi_ac, ac),
        pick(c.phi_bc, bc),
        pick(c.phi_cc, cc),
        pick(c.phi_beta, beta),
        pick(c.phi_ek_fck, ratio.unwrap_or(300.0)),
    )
}

/// §5.1.4 critical slenderness λc = cc·√(β·Ek/fck) (5.1.4-1).
pub fn gb_lambda_c(category: GbMaterialCategory, c: &GbCoefficients) -> f64 {
    let (_, _, cc, beta, ratio) = gb_phi_coefficients(category, c);
    cc * (beta * ratio).sqrt()
}

/// Beam lateral-stability factor φl of a solid rectangular beam
/// (adapted segmented form, partial): λB = √(lb·h)/b (≤ 50),
/// λm = phi_l_m·√(1.05E/fm); above λm φl = phi_l_a·E/(λB²fm),
/// below φl = 1/(1+λB²fm/(phi_l_b·E)), capped at 1.
pub fn gb_phi_l(sec: &TimberSection, lb: f64, fm: f64, e: f64, c: &GbCoefficients) -> f64 {
    if lb <= 0.0 || sec.b <= 0.0 || fm <= 0.0 || e <= 0.0 {
        return 1.0;
    }
    let lam_b = ((lb * sec.h).sqrt() / sec.b).min(50.0);
    let lam_m = c.phi_l_m * (1.05 * e / fm).sqrt();
    let phi_l = if lam_b > lam_m {
        c.phi_l_a * e / (lam_b * lam_b * fm)
    } else {
        1.0 / (1.0 + lam_b * lam_b * fm / (c.phi_l_b * e))
    };
    phi_l.min(1.0)
}

/// GB 50005 member check.  `grade` values already include any user
/// override; adjustment factors are applied here.
pub fn gb_check_member(
    sec: &TimberSection,
    par: &TimberParams,
    f: &MemberForces,
    grade: &GbTimberGrade,
    c: &GbCoefficients,
) -> MemberCheckResult {
    let adj = c.adjustment();
    let (fm, fc, ft, fv) = (
        grade.fm * adj,
        grade.fc * adj,
        grade.ft * adj,
        grade.fv * adj,
    );
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    let n = f.n;
    let lam_major = par.l0_major / sec.r_major();
    let lam_minor = par.l0_minor / sec.r_minor();
    let lam = lam_major.max(lam_minor);
    let category = par
        .gb_category
        .unwrap_or_else(|| gb_category_for_grade(grade.name));
    let phi = gb_phi(lam, category, c);
    // §5.1.3 notch area A0 for the stability check.
    let a0 = sec.a * gb_notch_a0_ratio(par.notch, sec.a_net / sec.a);
    if par.notch == 3 {
        warnings
            .push("asymmetric edge notch: §5.1.3 requires eccentric-compression check (partial)");
    }
    // Axial strength.
    if n >= 0.0 {
        checks.push(check(
            "gb50005.tension",
            "Axial tension strength",
            "§5.1",
            0,
            n / sec.a_net,
            ft,
            vec![("σt", n / sec.a_net), ("ft", ft)],
        ));
    } else {
        checks.push(check(
            "gb50005.compression",
            "Axial compression strength",
            "§5.1",
            0,
            -n / sec.a_net,
            fc,
            vec![("σc", -n / sec.a_net), ("fc", fc)],
        ));
        checks.push(check(
            "gb50005.buckling",
            "Axial compression stability",
            "§5.1.4",
            1,
            -n / (phi * a0),
            fc,
            vec![
                ("λ", lam),
                ("λc", gb_lambda_c(category, c)),
                ("φ", phi),
                ("A0/A", a0 / sec.a),
                ("fc", fc),
            ],
        ));
    }
    // Bending strength (major + minor, linear sum — partial for
    // biaxial, GB treats mainly uniaxial bending).
    let sig_m = f.m_major.abs() / sec.s_major + f.m_minor.abs() / sec.s_minor;
    if sig_m > 0.0 {
        checks.push(check(
            "gb50005.bending",
            "Bending strength",
            "§5.2",
            2,
            sig_m,
            fm,
            vec![("σm", sig_m), ("fm", fm)],
        ));
        // Lateral stability of the beam (solid rectangular).
        if !sec.round && par.lb > 0.0 {
            let phi_l = gb_phi_l(sec, par.lb, fm, grade.e, c);
            if phi_l < 1.0 {
                checks.push(check(
                    "gb50005.ltb",
                    "Bending lateral stability",
                    "§5.2",
                    2,
                    f.m_major.abs() / (phi_l * sec.s_major),
                    fm,
                    vec![("φl", phi_l), ("fm", fm)],
                ));
            }
        }
    }
    // Shear: τ = 3V/(2A) rectangular, 4V/(3A) round.
    let v = f.v_major.abs().max(f.v_minor.abs());
    if v > 0.0 {
        let tau = if sec.round {
            4.0 * v / (3.0 * sec.a)
        } else {
            3.0 * v / (2.0 * sec.a)
        };
        checks.push(check(
            "gb50005.shear",
            "Shear strength",
            "§5.2",
            3,
            tau,
            fv,
            vec![("τ", tau), ("fv", fv)],
        ));
    }
    // Combined axial + bending.
    if sig_m > 0.0 && n != 0.0 {
        if n > 0.0 {
            let value = n / (sec.a_net * ft) + sig_m / fm;
            checks.push(MemberCheck::interaction(
                "gb50005.combined_tension",
                "Tension + bending",
                "§5.3",
                4,
                value,
                vec![("N/(An·ft)", n / (sec.a_net * ft)), ("σm/fm", sig_m / fm)],
            ));
        } else {
            // Strength: N/(An·fc) + (M + N·e0)/(W·fm) ≤ 1.
            let e0 = c.e0_ratio * sec.h;
            let m_tot = f.m_major.abs() + (-n) * e0;
            let strength = -n / (sec.a_net * fc)
                + m_tot / (sec.s_major * fm)
                + f.m_minor.abs() / (sec.s_minor * fm);
            checks.push(MemberCheck::interaction(
                "gb50005.combined_compression",
                "Compression + bending (strength)",
                "§5.3",
                4,
                strength,
                vec![("N/(An·fc)", -n / (sec.a_net * fc)), ("e0", e0)],
            ));
            // Stability in the bending plane: N/(φ·φm·A) ≤ fc with
            // φm = (1−k)²(1−k0) (adapted form, partial).
            let denom = sec.s_major * fm * (1.0 + (-n / (sec.a * fc)).sqrt());
            let k = m_tot / denom;
            let k0 = (-n) * e0 / denom;
            let phi_m = (1.0 - k).powi(2) * (1.0 - k0);
            let stab = if phi_m > 0.0 {
                -n / (phi * phi_m * a0 * fc)
            } else {
                f64::INFINITY
            };
            checks.push(MemberCheck::interaction(
                "gb50005.combined_stability",
                "Compression + bending (stability)",
                "§5.3",
                4,
                stab,
                vec![("φ", phi), ("φm", phi_m), ("k", k)],
            ));
            // Out of plane: N/(φy·A·fc) + (M/(φl·W·fm))² ≤ 1.
            let phi_y = gb_phi(lam_minor, category, c);
            let phi_l = if sec.round {
                1.0
            } else {
                gb_phi_l(sec, par.lb, fm, grade.e, c)
            };
            let oop =
                -n / (phi_y * a0 * fc) + (f.m_major.abs() / (phi_l * sec.s_major * fm)).powi(2);
            checks.push(MemberCheck::interaction(
                "gb50005.combined_out_of_plane",
                "Compression + bending (out of plane)",
                "§5.3",
                4,
                oop,
                vec![("φy", phi_y), ("φl", phi_l)],
            ));
        }
    }
    // Slenderness limit.
    let lam_limit = if par.lambda_limit > 0.0 {
        par.lambda_limit
    } else if n < 0.0 {
        c.lambda_limit_comp
    } else {
        c.lambda_limit_tens
    };
    checks.push(check(
        "gb50005.slenderness",
        "Slenderness limit",
        "§5.1",
        5,
        lam,
        lam_limit,
        vec![("λ", lam), ("[λ]", lam_limit)],
    ));
    if sec.round {
        warnings.push("round section: shear/bending use gross properties (partial)");
    }
    MemberCheckResult {
        class_label: grade.name.to_string(),
        checks,
        warnings,
    }
}

// ── EN 1995-1-1 ──────────────────────────────────────────────────────────

/// One EN 338 strength class (characteristic values, MPa; ρk kg/m³).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ec5Class {
    pub name: &'static str,
    pub fm_k: f64,
    pub ft0_k: f64,
    pub fc0_k: f64,
    pub fv_k: f64,
    pub e0_mean: f64,
    pub e0_05: f64,
    pub rho_k: f64,
    pub status: VerificationStatus,
}

#[allow(clippy::too_many_arguments)]
const fn ec(
    name: &'static str,
    fm_k: f64,
    ft0_k: f64,
    fc0_k: f64,
    fv_k: f64,
    e0_mean: f64,
    e0_05: f64,
    rho_k: f64,
) -> Ec5Class {
    Ec5Class {
        name,
        fm_k,
        ft0_k,
        fc0_k,
        fv_k,
        e0_mean,
        e0_05,
        rho_k,
        status: VerificationStatus::VerifiedSecondary,
    }
}

/// EN 338:2016 strength classes (softwood C verified against the
/// published table; hardwood D verified-secondary).
pub const EC5_CLASSES: &[Ec5Class] = &[
    ec("C14", 14.0, 7.2, 16.0, 3.0, 7_000.0, 4_700.0, 290.0),
    ec("C16", 16.0, 8.5, 17.0, 3.2, 8_000.0, 5_400.0, 310.0),
    ec("C18", 18.0, 10.0, 18.0, 3.4, 9_000.0, 6_000.0, 320.0),
    ec("C20", 20.0, 11.5, 19.0, 3.6, 9_500.0, 6_400.0, 330.0),
    ec("C22", 22.0, 13.0, 20.0, 3.8, 10_000.0, 6_700.0, 340.0),
    ec("C24", 24.0, 14.5, 21.0, 4.0, 11_000.0, 7_400.0, 350.0),
    ec("C27", 27.0, 16.5, 22.0, 4.0, 11_500.0, 7_700.0, 360.0),
    ec("C30", 30.0, 19.0, 24.0, 4.0, 12_000.0, 8_000.0, 380.0),
    ec("C35", 35.0, 22.5, 25.0, 4.0, 13_000.0, 8_700.0, 390.0),
    ec("C40", 40.0, 26.0, 27.0, 4.0, 14_000.0, 9_400.0, 400.0),
    ec("C45", 45.0, 30.0, 29.0, 4.0, 15_000.0, 10_100.0, 410.0),
    ec("C50", 50.0, 33.5, 30.0, 4.0, 16_000.0, 10_700.0, 430.0),
    ec("D30", 30.0, 18.0, 23.0, 4.0, 11_000.0, 9_200.0, 530.0),
    ec("D35", 35.0, 21.0, 25.0, 4.0, 12_000.0, 10_100.0, 540.0),
    ec("D40", 40.0, 24.0, 26.0, 4.0, 13_000.0, 10_900.0, 550.0),
    ec("D50", 50.0, 30.0, 29.0, 4.0, 14_000.0, 11_800.0, 620.0),
    ec("D60", 60.0, 36.0, 32.0, 4.5, 17_000.0, 14_300.0, 700.0),
    ec("D70", 70.0, 42.0, 34.0, 5.0, 20_000.0, 16_800.0, 900.0),
];

pub fn ec5_class(name: &str) -> Option<&'static Ec5Class> {
    EC5_CLASSES.iter().find(|g| g.name == name)
}

/// Load-duration class (EN 1995-1-1 Table 2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadDuration {
    Permanent,
    LongTerm,
    MediumTerm,
    ShortTerm,
    Instantaneous,
}

impl LoadDuration {
    pub const ALL: [LoadDuration; 5] = [
        LoadDuration::Permanent,
        LoadDuration::LongTerm,
        LoadDuration::MediumTerm,
        LoadDuration::ShortTerm,
        LoadDuration::Instantaneous,
    ];
    pub fn label(self) -> &'static str {
        match self {
            LoadDuration::Permanent => "Permanent",
            LoadDuration::LongTerm => "Long-term",
            LoadDuration::MediumTerm => "Medium-term",
            LoadDuration::ShortTerm => "Short-term",
            LoadDuration::Instantaneous => "Instantaneous",
        }
    }
    pub fn from_u8(v: u8) -> LoadDuration {
        LoadDuration::ALL[(v as usize).min(4)]
    }
}

/// kmod for solid timber (EN 1995-1-1 Table 3.1): service class
/// 1/2/3 × load-duration class.
pub fn kmod_solid(service_class: u8, duration: LoadDuration) -> f64 {
    let i = duration as usize;
    match service_class {
        3 => [0.50, 0.55, 0.65, 0.70, 0.90][i],
        _ => [0.60, 0.70, 0.80, 0.90, 1.10][i],
    }
}

/// kdef for solid timber (EN 1995-1-1 Table 3.2).
pub fn kdef_solid(service_class: u8) -> f64 {
    match service_class {
        1 => 0.6,
        3 => 2.0,
        _ => 0.8,
    }
}

/// EN 1995 editable coefficients.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ec5Coefficients {
    /// γM partial factor, solid timber (§2.4.1 recommended 1.3).
    pub gamma_m: f64,
    /// βc straightness factor (§6.3.2: 0.2 solid, 0.1 glulam/LVL).
    pub beta_c: f64,
    /// km factor for biaxial bending (§6.1.6/6.2.3: 0.7 rectangular).
    pub k_m: f64,
    /// kcr crack factor for shear (§6.1.7 recommended 0.67).
    pub k_cr: f64,
    /// kh size-factor reference depth (mm) and exponent (§3.2).
    pub kh_ref_depth: f64,
    pub kh_exponent: f64,
    pub kh_cap: f64,
    /// σm,crit constant for rectangular softwood (§6.3.3: 0.78).
    pub crit_factor: f64,
    /// Effective-length factor for LTB lef = factor × lb (Table 6.1
    /// style; user value by load/restraint type).
    pub lef_factor: f64,
    /// Slenderness recommendation limit (user value; EC5 gives none
    /// for solid members in §6 — NA / practice value).
    pub lambda_limit: f64,
    /// Deflection limit denominator L/n (user / NA).
    pub defl_limit_den: f64,
    /// Creep multiplier on the SLS deflection ratio; 0 = auto
    /// (1 + kdef of the service class).
    pub creep_mult: f64,
}

impl Default for Ec5Coefficients {
    fn default() -> Self {
        Self {
            gamma_m: 1.3,
            beta_c: 0.2,
            k_m: 0.7,
            k_cr: 0.67,
            kh_ref_depth: 150.0,
            kh_exponent: 0.2,
            kh_cap: 1.3,
            crit_factor: 0.78,
            lef_factor: 1.0,
            lambda_limit: 150.0,
            defl_limit_den: 250.0,
            creep_mult: 0.0,
        }
    }
}

impl Ec5Coefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Ec5Coefficients::default();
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
                "gamma_m",
                "γM 材料分项系数（实木）",
                "",
                d.gamma_m,
                VerifiedSecondary,
                "EN 1995-1-1 Table 2.3 recommended (National Annex may differ)",
            ),
            p(
                "beta_c",
                "βc 直线度系数",
                "",
                d.beta_c,
                VerifiedSecondary,
                "EN 1995-1-1 §6.3.2(3) (0.2 solid timber, 0.1 glulam/LVL)",
            ),
            p(
                "k_m",
                "km 双向弯曲系数",
                "",
                d.k_m,
                VerifiedSecondary,
                "EN 1995-1-1 §6.1.6/§6.2.3 (0.7 rectangular, 1.0 other)",
            ),
            p(
                "k_cr",
                "kcr 抗剪开裂系数",
                "",
                d.k_cr,
                VerifiedSecondary,
                "EN 1995-1-1 §6.1.7(2) recommended 0.67 (National Annex may differ)",
            ),
            p(
                "kh_ref_depth",
                "kh 尺寸系数参考高度",
                "mm",
                d.kh_ref_depth,
                VerifiedSecondary,
                "EN 1995-1-1 §3.2(3) solid timber h < 150 mm",
            ),
            p(
                "kh_exponent",
                "kh 指数",
                "",
                d.kh_exponent,
                VerifiedSecondary,
                "EN 1995-1-1 §3.2(3) kh = (150/h)^0.2",
            ),
            p(
                "kh_cap",
                "kh 上限",
                "",
                d.kh_cap,
                VerifiedSecondary,
                "EN 1995-1-1 §3.2(3) kh ≤ 1.3",
            ),
            p(
                "crit_factor",
                "σm,crit 常数",
                "",
                d.crit_factor,
                VerifiedSecondary,
                "EN 1995-1-1 §6.3.3(2) rectangular softwood 0.78·b²/(h·lef)·E0,05",
            ),
            p(
                "lef_factor",
                "lef 有效长度系数",
                "",
                d.lef_factor,
                Partial,
                "EN 1995-1-1 Table 6.1 by load/restraint type (user value)",
            ),
            p(
                "lambda_limit",
                "长细比限值（用户）",
                "",
                d.lambda_limit,
                Partial,
                "EN 1995-1-1 §6 gives no member slenderness limit (practice value)",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n（用户/NA）",
                "",
                d.defl_limit_den,
                Partial,
                "EN 1995-1-1 §7.2 / National Annex (user value)",
            ),
            p(
                "creep_mult",
                "挠度徐变放大系数（0=1+kdef）",
                "",
                d.creep_mult,
                Partial,
                "EN 1995-1-1 §2.2.3/§7.2 final deformation (simplified multiplier)",
            ),
        ]
    }
}

/// EN 1995 column buckling factor kc (§6.3.2) for one axis.
pub fn ec5_kc(lambda: f64, fc0_k: f64, e0_05: f64, beta_c: f64) -> (f64, f64) {
    let lam_rel = lambda / std::f64::consts::PI * (fc0_k / e0_05).sqrt();
    if lam_rel <= 0.3 {
        return (1.0, lam_rel);
    }
    let k = 0.5 * (1.0 + beta_c * (lam_rel - 0.3) + lam_rel * lam_rel);
    let kc = 1.0 / (k + (k * k - lam_rel * lam_rel).max(0.0).sqrt());
    (kc.min(1.0), lam_rel)
}

/// EN 1995 beam lateral-stability factor kcrit (§6.3.3).
pub fn ec5_kcrit(
    sec: &TimberSection,
    lb: f64,
    fm_k: f64,
    e0_05: f64,
    c: &Ec5Coefficients,
) -> (f64, f64) {
    let lef = c.lef_factor * lb;
    if lef <= 0.0 || sec.h <= 0.0 {
        return (1.0, 0.0);
    }
    let sigma_crit = c.crit_factor * sec.b * sec.b * e0_05 / (sec.h * lef);
    let lam_rel_m = (fm_k / sigma_crit).sqrt();
    let kcrit = if lam_rel_m <= 0.75 {
        1.0
    } else if lam_rel_m <= 1.4 {
        1.56 - 0.75 * lam_rel_m
    } else {
        1.0 / (lam_rel_m * lam_rel_m)
    };
    (kcrit, lam_rel_m)
}

/// kh size factor for bending/tension (solid timber, §3.2).
pub fn ec5_kh(depth_mm: f64, c: &Ec5Coefficients) -> f64 {
    if depth_mm <= 0.0 || depth_mm >= c.kh_ref_depth {
        1.0
    } else {
        (c.kh_ref_depth / depth_mm)
            .powf(c.kh_exponent)
            .min(c.kh_cap)
    }
}

/// EN 1995 member check.  `kmod` already resolved by the caller
/// (service class × duration, or user override).
pub fn ec5_check_member(
    sec: &TimberSection,
    par: &TimberParams,
    f: &MemberForces,
    class: &Ec5Class,
    kmod: f64,
    c: &Ec5Coefficients,
) -> MemberCheckResult {
    let kh = ec5_kh(sec.h, c);
    let fm_d = kmod * kh * class.fm_k / c.gamma_m;
    let ft_d = kmod * kh * class.ft0_k / c.gamma_m;
    let fc_d = kmod * class.fc0_k / c.gamma_m;
    let fv_d = kmod * class.fv_k / c.gamma_m;
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    let n = f.n;
    let lam_major = par.l0_major / sec.r_major();
    let lam_minor = par.l0_minor / sec.r_minor();
    let (kc_major, lam_rel_major) = ec5_kc(lam_major, class.fc0_k, class.e0_05, c.beta_c);
    let (kc_minor, lam_rel_minor) = ec5_kc(lam_minor, class.fc0_k, class.e0_05, c.beta_c);
    let sig_c = if n < 0.0 { -n / sec.a } else { 0.0 };
    let sig_t = if n > 0.0 { n / sec.a_net } else { 0.0 };
    let sig_m_major = f.m_major.abs() / sec.s_major;
    let sig_m_minor = f.m_minor.abs() / sec.s_minor;
    if n > 0.0 {
        checks.push(check(
            "ec5.tension",
            "Tension parallel to grain",
            "§6.1.2",
            0,
            sig_t,
            ft_d,
            vec![("σt,0,d", sig_t), ("ft,0,d", ft_d), ("kmod", kmod)],
        ));
    }
    if n < 0.0 {
        checks.push(check(
            "ec5.compression",
            "Compression parallel to grain",
            "§6.1.4",
            0,
            sig_c,
            fc_d,
            vec![("σc,0,d", sig_c), ("fc,0,d", fc_d), ("kmod", kmod)],
        ));
        let kc = kc_major.min(kc_minor);
        checks.push(check(
            "ec5.buckling",
            "Column buckling",
            "§6.3.2",
            1,
            sig_c,
            kc * fc_d,
            vec![
                ("kc,y", kc_major),
                ("kc,z", kc_minor),
                ("λrel,y", lam_rel_major),
                ("λrel,z", lam_rel_minor),
            ],
        ));
    }
    if sig_m_major > 0.0 || sig_m_minor > 0.0 {
        let value = (sig_m_major + c.k_m * sig_m_minor) / fm_d;
        let value2 = (c.k_m * sig_m_major + sig_m_minor) / fm_d;
        checks.push(MemberCheck::interaction(
            "ec5.bending",
            "Bending (biaxial)",
            "§6.1.6",
            2,
            value.max(value2),
            vec![
                ("σm,y,d", sig_m_major),
                ("σm,z,d", sig_m_minor),
                ("fm,d", fm_d),
                ("kh", kh),
            ],
        ));
        if !sec.round && par.lb > 0.0 && sig_m_major > 0.0 {
            let (kcrit, lam_rel_m) = ec5_kcrit(sec, par.lb, class.fm_k, class.e0_05, c);
            if kcrit < 1.0 {
                checks.push(check(
                    "ec5.ltb",
                    "Beam lateral stability",
                    "§6.3.3",
                    2,
                    sig_m_major,
                    kcrit * fm_d,
                    vec![("kcrit", kcrit), ("λrel,m", lam_rel_m)],
                ));
            }
        }
    }
    let v = f.v_major.abs().max(f.v_minor.abs());
    if v > 0.0 {
        let tau = if sec.round {
            4.0 * v / (3.0 * sec.a)
        } else {
            3.0 * v / (2.0 * c.k_cr * sec.a)
        };
        checks.push(check(
            "ec5.shear",
            "Shear",
            "§6.1.7",
            3,
            tau,
            fv_d,
            vec![("τd", tau), ("fv,d", fv_d), ("kcr", c.k_cr)],
        ));
    }
    // Combined axial + bending.
    if (sig_m_major > 0.0 || sig_m_minor > 0.0) && n != 0.0 {
        if n > 0.0 {
            let v1 = sig_t / ft_d + sig_m_major / fm_d + c.k_m * sig_m_minor / fm_d;
            let v2 = sig_t / ft_d + c.k_m * sig_m_major / fm_d + sig_m_minor / fm_d;
            checks.push(MemberCheck::interaction(
                "ec5.combined_tension",
                "Tension + bending",
                "§6.2.3",
                4,
                v1.max(v2),
                vec![("σt,0,d/ft,0,d", sig_t / ft_d)],
            ));
        } else {
            // Cross-section §6.2.4 (squared axial term).
            let cs1 = (sig_c / fc_d).powi(2) + sig_m_major / fm_d + c.k_m * sig_m_minor / fm_d;
            let cs2 = (sig_c / fc_d).powi(2) + c.k_m * sig_m_major / fm_d + sig_m_minor / fm_d;
            checks.push(MemberCheck::interaction(
                "ec5.combined_section",
                "Compression + bending (cross-section)",
                "§6.2.4",
                4,
                cs1.max(cs2),
                vec![("σc,0,d/fc,0,d", sig_c / fc_d)],
            ));
            // Member §6.3.2 eq. (6.23)/(6.24): linear axial term.
            let m1 = sig_c / (kc_major * fc_d) + sig_m_major / fm_d + c.k_m * sig_m_minor / fm_d;
            let m2 = sig_c / (kc_minor * fc_d) + c.k_m * sig_m_major / fm_d + sig_m_minor / fm_d;
            checks.push(MemberCheck::interaction(
                "ec5.combined_member",
                "Compression + bending (member)",
                "§6.3.2",
                4,
                m1.max(m2),
                vec![("kc,y", kc_major), ("kc,z", kc_minor)],
            ));
        }
    }
    // Combined compression + LTB, eq. (6.35).
    if n < 0.0 && sig_m_major > 0.0 && !sec.round && par.lb > 0.0 {
        let (kcrit, _lam_rel_m) = ec5_kcrit(sec, par.lb, class.fm_k, class.e0_05, c);
        if kcrit < 1.0 {
            let value = (sig_m_major / (kcrit * fm_d)).powi(2) + sig_c / (kc_minor * fc_d);
            checks.push(MemberCheck::interaction(
                "ec5.combined_ltb",
                "Compression + bending (LTB)",
                "§6.3.3",
                4,
                value,
                vec![("kcrit", kcrit), ("kc,z", kc_minor)],
            ));
        }
    }
    let lam = lam_major.max(lam_minor);
    let lam_limit = if par.lambda_limit > 0.0 {
        par.lambda_limit
    } else {
        c.lambda_limit
    };
    checks.push(check(
        "ec5.slenderness",
        "Slenderness (user limit)",
        "§6 (user)",
        5,
        lam,
        lam_limit,
        vec![("λ", lam), ("[λ]", lam_limit)],
    ));
    if sec.round {
        warnings.push("round section: kh/kcrit rectangular forms not applied (partial)");
    }
    MemberCheckResult {
        class_label: class.name.to_string(),
        checks,
        warnings,
    }
}

#[cfg(test)]
#[path = "timber_tests.rs"]
mod tests;
