//! EN 1993-1-1 *Eurocode 3: Design of steel structures — Part 1-1*
//! steel member checks (Civil NX *Design › Steel Design*, legacy-rewrite
//! round 3, 2026-12).
//!
//! Pure functions on one member section and one set of internal forces
//! (see [`crate::steel_member`] for units/axes; EC3 y-y = major axis,
//! z-z = minor axis).  Load combinations are the user's (EN 1990 sets
//! are not generated or verified here).
//!
//! Verification status (checked 2026-12-13 against secondary sources
//! quoting EN 1993-1-1:2005 — a provisions register read from the
//! standard, Bentley STAAD.Pro EC3 verification examples and published
//! worked examples): clause structure and the §5.5 / §6.2 / §6.3
//! formulas implemented here are **verified-secondary**; the Annex B
//! interaction-factor table body, Table 6.2 rows beyond rolled/welded I
//! and hollow sections, the §6.2.9 box exponents and the S355 fu value
//! (490 N/mm² per the 2009 corrigendum to Table 3.1, 510 in the first
//! print) are **partial**.  Every code value is GUI-editable with its
//! default shown ([`Coefficients::provenance`]); γM0/γM1/γM2 are the
//! recommended values of §6.1(1) NOTE 2B / §6.1(2) — a National Annex
//! may differ.
//!
//! Scope: cross-section classification (Table 5.2, α/ψ web expressions),
//! tension (§6.2.3, gross + net), compression (§6.2.4), bending
//! (§6.2.5, Wpl/Wel by class), shear (§6.2.6, Av forms), bending+shear
//! (§6.2.8), bending+axial cross-section (§6.2.9), flexural buckling
//! (§6.3.1, curves a0–d, Table 6.1 α, Table 6.2 selection), lateral-
//! torsional buckling (§6.3.2 general case, Mcr with C1, Tables
//! 6.3/6.4), combined axial+bending member interaction (§6.3.3 with
//! **Annex B Method 2** k factors — the simplified method, not Annex A),
//! and a deflection-ratio check (serviceability limit chosen by the
//! user / National Annex; §7 gives no single value).  Not modelled
//! (partial): Class 4 effective sections (EN 1993-1-5 — checked as
//! Class 3 with a warning), shear buckling (EN 1993-1-5 §5), torsional
//! / flexural-torsional buckling (§6.3.1.4), torsion (§6.2.7), the
//! §6.3.2.3 rolled-section LTB case and χLT,mod, Annex A interaction
//! factors, fatigue, connections (EN 1993-1-8).

use crate::steel_member::{MemberCheck, MemberCheckResult, MemberForces, MemberSection, ShapeKind};
use crate::time_dependent::{ParamInfo, VerificationStatus};

// ── Steel grades (Table 3.1) ─────────────────────────────────────────────

/// One EN grade: fy/fu (MPa) for t ≤ 40 mm and 40 < t ≤ 80 mm.
#[derive(Debug, Clone, Copy)]
pub struct Ec3Grade {
    pub name: &'static str,
    pub fy_40: f64,
    pub fu_40: f64,
    pub fy_80: f64,
    pub fu_80: f64,
    pub status: VerificationStatus,
}

pub const GRADES: &[Ec3Grade] = &[
    Ec3Grade {
        name: "S235",
        fy_40: 235.0,
        fu_40: 360.0,
        fy_80: 215.0,
        fu_80: 360.0,
        status: VerificationStatus::VerifiedSecondary,
    },
    Ec3Grade {
        name: "S275",
        fy_40: 275.0,
        fu_40: 430.0,
        fy_80: 255.0,
        fu_80: 410.0,
        status: VerificationStatus::VerifiedSecondary,
    },
    Ec3Grade {
        name: "S355",
        fy_40: 355.0,
        // 490 per the 2009 corrigendum to Table 3.1 (510 first print).
        fu_40: 490.0,
        fy_80: 335.0,
        fu_80: 470.0,
        status: VerificationStatus::Partial,
    },
    Ec3Grade {
        name: "S460",
        fy_40: 460.0,
        fu_40: 540.0,
        fy_80: 430.0,
        fu_80: 540.0,
        status: VerificationStatus::VerifiedSecondary,
    },
];

pub fn grade(name: &str) -> Option<&'static Ec3Grade> {
    GRADES.iter().find(|g| g.name == name)
}

impl Ec3Grade {
    /// (fy, fu) for plate thickness t (mm); beyond 80 mm the 80 mm row
    /// (partial — the product standard governs there).
    pub fn values(&self, t: f64) -> (f64, f64) {
        if t <= 40.0 {
            (self.fy_40, self.fu_40)
        } else {
            (self.fy_80, self.fu_80)
        }
    }
}

/// Elastic modulus E (MPa), §3.2.6.
pub const E_STEEL: f64 = 210_000.0;
/// Shear modulus G (MPa), §3.2.6 (≈ E/2(1+ν)).
pub const G_STEEL: f64 = 81_000.0;

// ── Coefficients (all GUI-editable) ──────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// E (MPa), §3.2.6.
    pub e_mpa: f64,
    /// G (MPa), §3.2.6.
    pub g_mpa: f64,
    /// γM0 cross-section resistance (§6.1).
    pub gamma_m0: f64,
    /// γM1 member buckling resistance (§6.1).
    pub gamma_m1: f64,
    /// γM2 net-section fracture (§6.1).
    pub gamma_m2: f64,
    /// η shear-area factor (§6.2.6(3)); recommended 1.20, some NAs 1.0.
    pub eta_shear: f64,
    /// α imperfection factor, curve a0 (Table 6.1).
    pub alpha_a0: f64,
    /// α, curve a.
    pub alpha_a: f64,
    /// α, curve b.
    pub alpha_b: f64,
    /// α, curve c.
    pub alpha_c: f64,
    /// α, curve d.
    pub alpha_d: f64,
    /// C1 default for Mcr (uniform moment = 1.0; per-member override).
    pub c1_default: f64,
    /// λ̄LT limit below which LTB may be ignored (§6.3.2.2(4)).
    pub lambda_lt_ignore: f64,
    /// Deflection limit denominator L/n (user / National Annex).
    pub defl_limit_den: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            e_mpa: E_STEEL,
            g_mpa: G_STEEL,
            gamma_m0: 1.0,
            gamma_m1: 1.0,
            gamma_m2: 1.25,
            eta_shear: 1.20,
            alpha_a0: 0.13,
            alpha_a: 0.21,
            alpha_b: 0.34,
            alpha_c: 0.49,
            alpha_d: 0.76,
            c1_default: 1.0,
            lambda_lt_ignore: 0.4,
            defl_limit_den: 250.0,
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
                "e_mpa",
                "E 弹性模量",
                "MPa",
                d.e_mpa,
                VerifiedSecondary,
                "EN 1993-1-1 §3.2.6",
            ),
            p(
                "g_mpa",
                "G 剪切模量",
                "MPa",
                d.g_mpa,
                VerifiedSecondary,
                "EN 1993-1-1 §3.2.6",
            ),
            p(
                "gamma_m0",
                "γM0 截面抗力分项系数",
                "",
                d.gamma_m0,
                VerifiedSecondary,
                "EN 1993-1-1 §6.1(1) NOTE 2B (National Annex may differ)",
            ),
            p(
                "gamma_m1",
                "γM1 构件稳定分项系数",
                "",
                d.gamma_m1,
                VerifiedSecondary,
                "EN 1993-1-1 §6.1(1) NOTE 2B (National Annex may differ)",
            ),
            p(
                "gamma_m2",
                "γM2 净截面断裂分项系数",
                "",
                d.gamma_m2,
                VerifiedSecondary,
                "EN 1993-1-1 §6.1(2) (National Annex may differ)",
            ),
            p(
                "eta_shear",
                "η 抗剪面积系数",
                "",
                d.eta_shear,
                VerifiedSecondary,
                "EN 1993-1-1 §6.2.6(3) (some National Annexes: 1.0)",
            ),
            p(
                "alpha_a0",
                "α 缺陷系数 曲线 a0",
                "",
                d.alpha_a0,
                VerifiedSecondary,
                "EN 1993-1-1 Table 6.1",
            ),
            p(
                "alpha_a",
                "α 缺陷系数 曲线 a",
                "",
                d.alpha_a,
                VerifiedSecondary,
                "EN 1993-1-1 Table 6.1",
            ),
            p(
                "alpha_b",
                "α 缺陷系数 曲线 b",
                "",
                d.alpha_b,
                VerifiedSecondary,
                "EN 1993-1-1 Table 6.1",
            ),
            p(
                "alpha_c",
                "α 缺陷系数 曲线 c",
                "",
                d.alpha_c,
                VerifiedSecondary,
                "EN 1993-1-1 Table 6.1",
            ),
            p(
                "alpha_d",
                "α 缺陷系数 曲线 d",
                "",
                d.alpha_d,
                VerifiedSecondary,
                "EN 1993-1-1 Table 6.1",
            ),
            p(
                "c1_default",
                "C1 默认（Mcr 弯矩分布系数）",
                "",
                d.c1_default,
                Partial,
                "EN 1993-1-1 §6.3.2.2(2): Mcr from literature (NCCI SN003); C1 = 1.0 uniform moment",
            ),
            p(
                "lambda_lt_ignore",
                "λ̄LT 忽略侧扭屈曲限值",
                "",
                d.lambda_lt_ignore,
                VerifiedSecondary,
                "EN 1993-1-1 §6.3.2.2(4)",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n（使用性能）",
                "",
                d.defl_limit_den,
                Partial,
                "User / National Annex choice (EN 1993-1-1 §7; L/250 typical floor)",
            ),
        ]
    }
    fn alpha(&self, curve: BucklingCurve) -> f64 {
        match curve {
            BucklingCurve::A0 => self.alpha_a0,
            BucklingCurve::A => self.alpha_a,
            BucklingCurve::B => self.alpha_b,
            BucklingCurve::C => self.alpha_c,
            BucklingCurve::D => self.alpha_d,
        }
    }
}

// ── Buckling curves (§6.3.1) ─────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum BucklingCurve {
    A0,
    A,
    B,
    C,
    D,
}

impl BucklingCurve {
    pub fn label(self) -> &'static str {
        match self {
            BucklingCurve::A0 => "a0",
            BucklingCurve::A => "a",
            BucklingCurve::B => "b",
            BucklingCurve::C => "c",
            BucklingCurve::D => "d",
        }
    }
    pub fn from_i8(v: i8) -> Option<Self> {
        Some(match v {
            0 => BucklingCurve::A0,
            1 => BucklingCurve::A,
            2 => BucklingCurve::B,
            3 => BucklingCurve::C,
            4 => BucklingCurve::D,
            _ => return None,
        })
    }
    pub fn to_i8(self) -> i8 {
        self as i8
    }
}

/// Reduction factor χ for flexural buckling, §6.3.1.2:
/// Φ = 0.5[1 + α(λ̄−0.2) + λ̄²], χ = 1/(Φ+√(Φ²−λ̄²)) ≤ 1.
pub fn chi(lambda_bar: f64, curve: BucklingCurve, c: &Coefficients) -> f64 {
    chi_alpha(lambda_bar, c.alpha(curve))
}

pub fn chi_alpha(lambda_bar: f64, alpha: f64) -> f64 {
    if lambda_bar <= 0.2 {
        return 1.0;
    }
    let phi = 0.5 * (1.0 + alpha * (lambda_bar - 0.2) + lambda_bar * lambda_bar);
    (1.0 / (phi + (phi * phi - lambda_bar * lambda_bar).max(0.0).sqrt())).min(1.0)
}

/// Default buckling curves (major y-y, minor z-z) per Table 6.2.
/// `s460` selects the S460 column.  Rows beyond rolled/welded I and
/// hollow sections are partial simplifications.
pub fn default_curves(
    kind: ShapeKind,
    rolled: bool,
    h_over_b: f64,
    tf: f64,
    s460: bool,
) -> (BucklingCurve, BucklingCurve) {
    use BucklingCurve::*;
    match kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee => {
            if rolled {
                if h_over_b > 1.2 {
                    if tf <= 40.0 {
                        if s460 { (A0, A0) } else { (A, B) }
                    } else if s460 {
                        (A, A)
                    } else {
                        (B, C)
                    }
                } else if tf <= 100.0 {
                    if s460 { (A, A) } else { (B, C) }
                } else if s460 {
                    (C, C)
                } else {
                    (D, D)
                }
            } else if tf <= 40.0 {
                (B, C)
            } else {
                (C, D)
            }
        }
        ShapeKind::Box | ShapeKind::Pipe => {
            // Hot-finished hollow: a (a0 for S460); cold-formed: c.
            // `rolled` is taken as hot-finished (partial convention).
            if rolled {
                if s460 { (A0, A0) } else { (A, A) }
            } else {
                (C, C)
            }
        }
        ShapeKind::Angle => (B, B),
        _ => (C, C),
    }
}

/// LTB buckling curve, general case Table 6.4 (rolled I: h/b ≤ 2 → b,
/// > 2 → c; welded I: h/b ≤ 2 → c, > 2 → d; other sections → d).
pub fn lt_curve(kind: ShapeKind, rolled: bool, h_over_b: f64) -> BucklingCurve {
    use BucklingCurve::*;
    match kind {
        ShapeKind::I | ShapeKind::Channel => {
            if rolled {
                if h_over_b <= 2.0 { B } else { C }
            } else if h_over_b <= 2.0 {
                C
            } else {
                D
            }
        }
        _ => D,
    }
}

/// χLT, general case §6.3.2.2: ΦLT = 0.5[1 + αLT(λ̄LT−0.2) + λ̄LT²],
/// χLT = 1/(ΦLT+√(ΦLT²−λ̄LT²)) ≤ 1 and ≤ 1/λ̄LT².
pub fn chi_lt(lambda_bar: f64, curve: BucklingCurve, c: &Coefficients) -> f64 {
    if lambda_bar <= c.lambda_lt_ignore {
        return 1.0;
    }
    let alpha = c.alpha(curve);
    let phi = 0.5 * (1.0 + alpha * (lambda_bar - 0.2) + lambda_bar * lambda_bar);
    let chi = 1.0 / (phi + (phi * phi - lambda_bar * lambda_bar).max(0.0).sqrt());
    chi.min(1.0).min(1.0 / (lambda_bar * lambda_bar))
}

/// Elastic critical moment Mcr (N·mm), doubly-symmetric section, fork
/// supports, load at the shear centre:
/// Mcr = C1·(π²E·I_minor/L²)·√(Iw/I_minor + L²G·J/(π²E·I_minor)).
/// EN 1993-1-1 gives no Mcr expression (§6.3.2.2(2)); this is the
/// standard literature form (NCCI SN003), C1 editable.
pub fn mcr(sec: &MemberSection, l: f64, c1: f64, c: &Coefficients) -> f64 {
    if l <= 0.0 || sec.i_minor <= 0.0 {
        return f64::INFINITY;
    }
    let pi2 = std::f64::consts::PI.powi(2);
    let base = pi2 * c.e_mpa * sec.i_minor / (l * l);
    let term = sec.cw / sec.i_minor + l * l * c.g_mpa * sec.j / (pi2 * c.e_mpa * sec.i_minor);
    c1 * base * term.max(0.0).sqrt()
}

// ── Classification (Table 5.2) ───────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SectionClass {
    Class1,
    Class2,
    Class3,
    Class4,
}

impl SectionClass {
    pub fn label(self) -> &'static str {
        match self {
            SectionClass::Class1 => "Class 1",
            SectionClass::Class2 => "Class 2",
            SectionClass::Class3 => "Class 3",
            SectionClass::Class4 => "Class 4",
        }
    }
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            1 => SectionClass::Class1,
            2 => SectionClass::Class2,
            3 => SectionClass::Class3,
            4 => SectionClass::Class4,
            _ => return None,
        })
    }
    /// Plastic resistance may be used (Classes 1–2).
    pub fn plastic(self) -> bool {
        self <= SectionClass::Class2
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Classification {
    pub class: SectionClass,
    pub flange_class: SectionClass,
    pub web_class: SectionClass,
    /// Flange c/t and web c/t (NaN when n/a).
    pub flange_ratio: f64,
    pub web_ratio: f64,
    pub epsilon: f64,
}

fn class_of(ratio: f64, limits: [f64; 3]) -> SectionClass {
    if ratio <= limits[0] {
        SectionClass::Class1
    } else if ratio <= limits[1] {
        SectionClass::Class2
    } else if ratio <= limits[2] {
        SectionClass::Class3
    } else {
        SectionClass::Class4
    }
}

/// Classify per Table 5.2.  `alpha` = compressed fraction of the web
/// (plastic stress distribution, for Classes 1/2), `psi` = elastic
/// stress ratio σ2/σ1 of the web (for Class 3); the caller derives
/// them from N and M (pure bending α = 0.5, ψ = −1; uniform compression
/// α = 1, ψ = 1).
pub fn classify(sec: &MemberSection, fy: f64, alpha: f64, psi: f64) -> Classification {
    let d = &sec.dims;
    let eps = (235.0 / fy).sqrt();
    let nan = f64::NAN;
    let a = alpha.clamp(0.0, 1.0);
    // Internal part in bending+compression (Table 5.2 sheet 1).
    let web_limits = [
        if a > 0.5 {
            396.0 * eps / (13.0 * a - 1.0)
        } else if a > 0.0 {
            36.0 * eps / a
        } else {
            72.0 * eps
        },
        if a > 0.5 {
            456.0 * eps / (13.0 * a - 1.0)
        } else if a > 0.0 {
            41.5 * eps / a
        } else {
            83.0 * eps
        },
        if psi > -1.0 {
            42.0 * eps / (0.67 + 0.33 * psi)
        } else {
            62.0 * eps * (1.0 - psi) * (-psi).sqrt()
        },
    ];
    let outstand_limits = [9.0 * eps, 10.0 * eps, 14.0 * eps];
    let internal_comp_limits = [33.0 * eps, 38.0 * eps, 42.0 * eps];
    let (flange_ratio, web_ratio, flange_class, web_class) = match sec.kind {
        ShapeKind::I | ShapeKind::Tee => {
            let fr = if d.tf > 0.0 {
                ((d.b - d.tw) / 2.0).max(0.0) / d.tf
            } else {
                nan
            };
            let wr = if d.tw > 0.0 {
                (d.h - 2.0 * d.tf).max(0.0) / d.tw
            } else {
                nan
            };
            (
                fr,
                wr,
                if fr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(fr, outstand_limits)
                },
                if wr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(wr, web_limits)
                },
            )
        }
        ShapeKind::Channel => {
            let fr = if d.tf > 0.0 {
                (d.b - d.tw).max(0.0) / d.tf
            } else {
                nan
            };
            let wr = if d.tw > 0.0 {
                (d.h - 2.0 * d.tf).max(0.0) / d.tw
            } else {
                nan
            };
            (
                fr,
                wr,
                if fr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(fr, outstand_limits)
                },
                if wr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(wr, web_limits)
                },
            )
        }
        ShapeKind::Box => {
            let fr = if d.tf > 0.0 {
                (d.b - 2.0 * d.tw).max(0.0) / d.tf
            } else {
                nan
            };
            let wr = if d.tw > 0.0 {
                (d.h - 2.0 * d.tf).max(0.0) / d.tw
            } else {
                nan
            };
            (
                fr,
                wr,
                if fr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(fr, internal_comp_limits)
                },
                if wr.is_nan() {
                    SectionClass::Class3
                } else {
                    class_of(wr, web_limits)
                },
            )
        }
        ShapeKind::Pipe => {
            let r = if d.tf > 0.0 { d.h / d.tf } else { nan };
            let lim = [50.0 * eps * eps, 70.0 * eps * eps, 90.0 * eps * eps];
            let cl = if r.is_nan() {
                SectionClass::Class3
            } else {
                class_of(r, lim)
            };
            (r, nan, cl, cl)
        }
        ShapeKind::Angle => {
            // Outstand limits (Table 5.2 sheet 3 angle rules simplified,
            // partial).
            let r = if d.tf > 0.0 { d.b.max(d.h) / d.tf } else { nan };
            let cl = if r.is_nan() {
                SectionClass::Class3
            } else {
                class_of(r, outstand_limits)
            };
            (r, nan, cl, cl)
        }
        ShapeKind::SolidRect | ShapeKind::SolidCircle => {
            (nan, nan, SectionClass::Class1, SectionClass::Class1)
        }
        ShapeKind::Other => (nan, nan, SectionClass::Class3, SectionClass::Class3),
    };
    Classification {
        class: flange_class.max(web_class),
        flange_class,
        web_class,
        flange_ratio,
        web_ratio,
        epsilon: eps,
    }
}

/// Shear area Av (mm²), §6.2.6(3): I/channel parallel to web
/// A − 2b·tf + (tw + 2r)·tw (r = 0 here, conservative) but not less
/// than η·hw·tw; box 2 walls; pipe 2A/π.
pub fn shear_area_major(sec: &MemberSection, c: &Coefficients) -> f64 {
    if sec.aw_major > 0.0 {
        return sec.aw_major;
    }
    let d = &sec.dims;
    match sec.kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee => {
            let hw = (d.h - 2.0 * d.tf).max(0.0);
            (sec.a - 2.0 * d.b * d.tf + d.tw * d.tw).max(c.eta_shear * hw * d.tw)
        }
        ShapeKind::Box => 2.0 * (d.h - 2.0 * d.tf).max(0.0) * d.tw,
        ShapeKind::Pipe => 2.0 * sec.a / std::f64::consts::PI,
        _ => sec.a * 0.5,
    }
}

// ── Annex B interaction factors (Method 2) ───────────────────────────────

/// Annex B k factors.  `ny`/`nz` = NEd/(χ·NRk/γM1) per axis,
/// `lambda_y/z` non-dimensional slendernesses, `cm_*` equivalent
/// uniform moment factors (Table B.3), `susceptible` = member
/// susceptible to torsional deformation (open sections; Table B.2),
/// otherwise Table B.1.  Table body partial (secondary sources).
#[allow(clippy::too_many_arguments)]
pub fn annex_b_k(
    class: SectionClass,
    susceptible: bool,
    lambda_y: f64,
    lambda_z: f64,
    ny: f64,
    nz: f64,
    cm_y: f64,
    cm_z: f64,
    cm_lt: f64,
) -> (f64, f64, f64, f64) {
    let plastic = class.plastic();
    let kyy = if plastic {
        (cm_y * (1.0 + (lambda_y - 0.2) * ny)).min(cm_y * (1.0 + 0.8 * ny))
    } else {
        (cm_y * (1.0 + 0.6 * lambda_y * ny)).min(cm_y * (1.0 + 0.6 * ny))
    };
    let kzz = (cm_z * (1.0 + (2.0 * lambda_z - 0.6) * nz)).min(cm_z * (1.0 + 1.4 * nz));
    let (kyz, kzy) = if susceptible {
        let kyz = if plastic { 0.6 * kzz } else { kzz };
        let denom = (cm_lt - 0.25).max(0.05);
        let kzy = if plastic {
            (1.0 - 0.1 * lambda_z / denom * nz).max(1.0 - 0.1 / denom * nz)
        } else {
            (1.0 - 0.05 * lambda_z / denom * nz).max(1.0 - 0.05 / denom * nz)
        };
        (kyz, kzy)
    } else {
        let kyz = if plastic { 0.6 * kzz } else { kzz };
        (kyz, 0.8 * kyy)
    };
    (kyy, kyz, kzy, kzz)
}

/// Equivalent uniform moment factor Cm (Table B.3, end-moment row):
/// Cm = 0.6 + 0.4ψ ≥ 0.4, ψ = smaller/larger end moment (signed).
pub fn cm_from_end_moments(m_a: f64, m_b: f64) -> f64 {
    let (big, small) = if m_a.abs() >= m_b.abs() {
        (m_a, m_b)
    } else {
        (m_b, m_a)
    };
    if big == 0.0 {
        return 1.0;
    }
    (0.6 + 0.4 * (small / big)).max(0.4)
}

// ── Member check ─────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberParams {
    /// Buckling length about the major axis Lcr,y (mm).
    pub lcr_major: f64,
    /// Buckling length about the minor axis Lcr,z (mm).
    pub lcr_minor: f64,
    /// Lateral-torsional buckling length Lcr,LT (mm).
    pub lcr_lt: f64,
    pub curve_major: BucklingCurve,
    pub curve_minor: BucklingCurve,
    /// C1 for Mcr.
    pub c1: f64,
    /// Cm factors (Table B.3; caller derives or overrides).
    pub cm_major: f64,
    pub cm_minor: f64,
    pub cm_lt: f64,
    pub class_override: Option<SectionClass>,
    /// Compression flange laterally restrained (χLT = 1).
    pub flange_restrained: bool,
}

/// Check one member.  `fy`/`fu` in MPa.
pub fn check_member(
    sec: &MemberSection,
    par: &MemberParams,
    f: &MemberForces,
    fy: f64,
    fu: f64,
    defl_ratio: Option<f64>,
    c: &Coefficients,
) -> MemberCheckResult {
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    let d = &sec.dims;
    // Web α/ψ from N and major moment (compression positive here).
    let n_comp = -f.n;
    let cw = (d.h - 2.0 * d.tf).max(0.0);
    let alpha = if cw > 0.0 && d.tw > 0.0 {
        (0.5 * (1.0 + n_comp / (fy * d.tw * cw))).clamp(0.0, 1.0)
    } else if n_comp > 0.0 {
        1.0
    } else {
        0.5
    };
    let sigma_n = n_comp / sec.a.max(1.0);
    let sigma_m = f.m_major.abs() / sec.s_major.max(1.0);
    let psi = if sigma_n + sigma_m > 0.0 {
        ((sigma_n - sigma_m) / (sigma_n + sigma_m)).clamp(-1.0, 1.0)
    } else {
        -1.0
    };
    let mut class = classify(sec, fy, alpha, psi);
    if let Some(o) = par.class_override {
        class.class = o;
        class.flange_class = o;
        class.web_class = o;
    }
    if class.class == SectionClass::Class4 {
        warnings.push(
            "Class 4: effective section (EN 1993-1-5) not modelled, checked as Class 3 (partial)",
        );
    }
    if sec.dims.h <= 0.0 || sec.dims.tf <= 0.0 {
        warnings.push("plate dimensions unknown: classification assumed Class 3 (partial)");
    }
    let plastic = class.class.plastic();
    let w_major = if plastic {
        sec.z_or_s_major()
    } else {
        sec.s_major
    };
    let w_minor = if plastic {
        sec.z_or_s_minor()
    } else {
        sec.s_minor
    };
    let n_rk = sec.a * fy;
    let my_rk = w_major * fy;
    let mz_rk = w_minor * fy;

    // ── Cross-section: tension / compression / bending / shear (§6.2) ──
    if f.n > 0.0 {
        let npl_rd = n_rk / c.gamma_m0;
        checks.push(MemberCheck::new(
            "ec3.tension",
            "Tension (gross section)",
            "6.2.3",
            0,
            f.n,
            npl_rd,
            vec![("Npl,Rd (N)", npl_rd)],
        ));
        if sec.a_net < sec.a {
            let nu_rd = 0.9 * sec.a_net * fu / c.gamma_m2;
            checks.push(MemberCheck::new(
                "ec3.tension_net",
                "Tension (net section)",
                "6.2.3",
                0,
                f.n,
                nu_rd,
                vec![("Nu,Rd (N)", nu_rd), ("An (mm²)", sec.a_net)],
            ));
        }
    }
    if n_comp > 0.0 {
        let nc_rd = n_rk / c.gamma_m0;
        checks.push(MemberCheck::new(
            "ec3.compression_cross",
            "Compression (cross-section)",
            "6.2.4",
            0,
            n_comp,
            nc_rd,
            vec![("Nc,Rd (N)", nc_rd)],
        ));
    }
    // Shear first: bending+shear reduction needs Vpl,Rd.
    let av = shear_area_major(sec, c);
    let vpl_rd = av * fy / (3.0f64.sqrt() * c.gamma_m0);
    if f.v_major != 0.0 {
        let hw_tw = if d.tw > 0.0 { cw / d.tw } else { 0.0 };
        if hw_tw > 72.0 * class.epsilon / c.eta_shear {
            warnings.push("hw/tw > 72ε/η: shear buckling (EN 1993-1-5 §5) not modelled (partial)");
        }
        checks.push(MemberCheck::new(
            "ec3.shear",
            "Shear",
            "6.2.6",
            3,
            f.v_major,
            vpl_rd,
            vec![("Vpl,Rd (N)", vpl_rd), ("Av (mm²)", av), ("hw/tw", hw_tw)],
        ));
    }
    if f.v_minor != 0.0 {
        let av_z = if sec.aw_minor > 0.0 {
            sec.aw_minor
        } else {
            sec.a - av.min(sec.a)
        };
        let v_rd = av_z.max(0.0) * fy / (3.0f64.sqrt() * c.gamma_m0);
        checks.push(MemberCheck::new(
            "ec3.shear_minor",
            "Shear, minor axis",
            "6.2.6",
            3,
            f.v_minor,
            v_rd,
            vec![("Vpl,Rd (N)", v_rd), ("Av (mm²)", av_z)],
        ));
    }
    // Bending resistance, reduced for shear above 0.5·Vpl,Rd (§6.2.8).
    let mut mc_major_rd = my_rk / c.gamma_m0;
    if f.v_major.abs() > 0.5 * vpl_rd && vpl_rd > 0.0 {
        let rho = (2.0 * f.v_major.abs() / vpl_rd - 1.0).powi(2);
        mc_major_rd =
            if plastic && matches!(sec.kind, ShapeKind::I | ShapeKind::Channel) && d.tw > 0.0 {
                // Eq. (6.30): [Wpl − ρ·Aw²/(4·tw)]·fy/γM0, Aw = hw·tw.
                let aw = cw * d.tw;
                ((sec.z_or_s_major() - rho * aw * aw / (4.0 * d.tw)).max(0.0) * fy) / c.gamma_m0
            } else {
                mc_major_rd * (1.0 - rho)
            };
        warnings.push("V > 0.5·Vpl,Rd: bending resistance reduced per §6.2.8");
    }
    if f.m_major != 0.0 {
        checks.push(MemberCheck::new(
            "ec3.bending_major",
            "Bending, major axis (cross-section)",
            "6.2.5",
            2,
            f.m_major,
            mc_major_rd,
            vec![
                ("Mc,Rd (N·mm)", mc_major_rd),
                ("W (mm³)", w_major),
                ("class", class.class as u8 as f64 + 1.0),
            ],
        ));
    }
    if f.m_minor != 0.0 {
        let mc_z = mz_rk / c.gamma_m0;
        checks.push(MemberCheck::new(
            "ec3.bending_minor",
            "Bending, minor axis (cross-section)",
            "6.2.5",
            2,
            f.m_minor,
            mc_z,
            vec![("Mc,Rd (N·mm)", mc_z), ("W (mm³)", w_minor)],
        ));
    }
    // Combined cross-section (§6.2.9).
    if f.n != 0.0 && (f.m_major != 0.0 || f.m_minor != 0.0) {
        let value = if plastic && n_comp > 0.0 {
            let n = n_comp / (n_rk / c.gamma_m0);
            let aw_ratio = if sec.a > 0.0 {
                ((sec.a - 2.0 * d.b * d.tf) / sec.a).clamp(0.0, 0.5)
            } else {
                0.0
            };
            let mn_y = (my_rk / c.gamma_m0 * (1.0 - n) / (1.0 - 0.5 * aw_ratio))
                .min(my_rk / c.gamma_m0)
                .max(0.0);
            let mn_z = if n <= aw_ratio {
                mz_rk / c.gamma_m0
            } else {
                mz_rk / c.gamma_m0 * (1.0 - ((n - aw_ratio) / (1.0 - aw_ratio)).powi(2)).max(0.0)
            };
            let (a_exp, b_exp) = match sec.kind {
                ShapeKind::Box | ShapeKind::Pipe => {
                    let e = (1.66 / (1.0 - 1.13 * n * n).max(0.1)).min(6.0);
                    (e, e)
                }
                _ => (2.0, (5.0 * n).max(1.0)),
            };
            (f.m_major.abs() / mn_y.max(1.0)).powf(a_exp)
                + (f.m_minor.abs() / mn_z.max(1.0)).powf(b_exp)
        } else {
            // Class 3 / tension: largest longitudinal stress (§6.2.9.2
            // form, γM0 on fy).
            let sigma = f.n.abs() / sec.a.max(1.0)
                + f.m_major.abs() / sec.s_major.max(1.0)
                + f.m_minor.abs() / sec.s_minor.max(1.0);
            sigma / (fy / c.gamma_m0)
        };
        checks.push(MemberCheck::interaction(
            "ec3.combined_cross",
            "Bending + axial (cross-section)",
            "6.2.9",
            4,
            value,
            vec![("n = N/Npl,Rd", n_comp / (n_rk / c.gamma_m0))],
        ));
    }

    // ── Member buckling (§6.3.1) ──
    let lambda1 = std::f64::consts::PI * (c.e_mpa / fy).sqrt();
    let lam_y = (par.lcr_major / sec.r_major().max(1.0)) / lambda1;
    let lam_z = (par.lcr_minor / sec.r_minor().max(1.0)) / lambda1;
    let chi_y = chi(lam_y, par.curve_major, c);
    let chi_z = chi(lam_z, par.curve_minor, c);
    if n_comp > 0.0 {
        let nb_y = chi_y * n_rk / c.gamma_m1;
        let nb_z = chi_z * n_rk / c.gamma_m1;
        checks.push(MemberCheck::new(
            "ec3.buckling",
            "Flexural buckling",
            "6.3.1",
            1,
            n_comp,
            nb_y.min(nb_z),
            vec![
                ("λ̄y", lam_y),
                ("λ̄z", lam_z),
                ("χy", chi_y),
                ("χz", chi_z),
                ("Nb,Rd y (N)", nb_y),
                ("Nb,Rd z (N)", nb_z),
            ],
        ));
        if matches!(
            sec.kind,
            ShapeKind::Channel | ShapeKind::Tee | ShapeKind::Angle
        ) {
            warnings
                .push("torsional / flexural-torsional buckling (§6.3.1.4) not modelled (partial)");
        }
    }

    // ── Lateral-torsional buckling (§6.3.2) ──
    let closed = matches!(sec.kind, ShapeKind::Box | ShapeKind::Pipe);
    let (chi_lt_val, lam_lt, m_cr) = if par.flange_restrained || closed {
        (1.0, 0.0, f64::INFINITY)
    } else {
        let mcr_v = mcr(sec, par.lcr_lt, par.c1, c);
        let lam = if mcr_v > 0.0 && mcr_v.is_finite() {
            (my_rk / mcr_v).sqrt()
        } else {
            0.0
        };
        let h_b = if d.b > 0.0 { d.h / d.b } else { 0.0 };
        (
            chi_lt(lam, lt_curve(sec.kind, sec.rolled, h_b), c),
            lam,
            mcr_v,
        )
    };
    if f.m_major != 0.0 && !closed {
        let mb_rd = chi_lt_val * my_rk / c.gamma_m1;
        checks.push(MemberCheck::new(
            "ec3.ltb",
            "Lateral-torsional buckling",
            "6.3.2",
            2,
            f.m_major,
            mb_rd,
            vec![
                ("χLT", chi_lt_val),
                ("λ̄LT", lam_lt),
                ("Mcr (N·mm)", if m_cr.is_finite() { m_cr } else { 0.0 }),
                ("Mb,Rd (N·mm)", mb_rd),
                ("C1", par.c1),
            ],
        ));
    }

    // ── Combined member interaction (§6.3.3, Annex B) ──
    if n_comp > 0.0 && (f.m_major != 0.0 || f.m_minor != 0.0) {
        let ny = n_comp / (chi_y * n_rk / c.gamma_m1);
        let nz = n_comp / (chi_z * n_rk / c.gamma_m1);
        let (kyy, kyz, kzy, kzz) = annex_b_k(
            class.class,
            !closed,
            lam_y,
            lam_z,
            ny,
            nz,
            par.cm_major,
            par.cm_minor,
            par.cm_lt,
        );
        let my_term = f.m_major.abs() / (chi_lt_val * my_rk / c.gamma_m1).max(1.0);
        let mz_term = f.m_minor.abs() / (mz_rk / c.gamma_m1).max(1.0);
        let v1 = ny + kyy * my_term + kyz * mz_term;
        let v2 = nz + kzy * my_term + kzz * mz_term;
        checks.push(MemberCheck::interaction(
            "ec3.combined_member",
            "Bending + compression (member, Annex B)",
            "6.3.3",
            4,
            v1.max(v2),
            vec![
                ("Eq. 6.61", v1),
                ("Eq. 6.62", v2),
                ("kyy", kyy),
                ("kyz", kyz),
                ("kzy", kzy),
                ("kzz", kzz),
                ("Cmy", par.cm_major),
                ("Cmz", par.cm_minor),
                ("CmLT", par.cm_lt),
            ],
        ));
    }

    if let Some(dr) = defl_ratio {
        checks.push(MemberCheck::new(
            "ec3.deflection",
            "Deflection limit",
            "SLS (§7, user)",
            5,
            dr,
            1.0 / c.defl_limit_den,
            vec![("|δ|/L", dr), ("L/n", c.defl_limit_den)],
        ));
    }

    MemberCheckResult {
        class_label: class.class.label().to_string(),
        checks,
        warnings,
    }
}

#[cfg(test)]
#[path = "en1993_tests.rs"]
mod tests;
