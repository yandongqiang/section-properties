//! ANSI/AISC 360-22 *Specification for Structural Steel Buildings*
//! steel member checks (Civil NX *Design › Steel Design*, legacy-rewrite
//! round 3, 2026-12).  LRFD (φ) and ASD (Ω) share the nominal strengths;
//! only the resistance side differs.  Load combinations are the user's:
//! LRFD and ASD use different combination sets (ASCE 7), which the app
//! states in the GUI and the report — this module does not generate or
//! verify combinations.
//!
//! Pure functions on one member section and one set of internal forces
//! (see [`crate::steel_member`] for units/axes; AISC x = major axis).
//!
//! Verification status (checked 2026-12-13 against secondary sources
//! that quote the specification text — a provisions register read from
//! ANSI/AISC 360-22, the AISC *Steel Construction Manual* design-value
//! tables, and worked examples cross-checked against Manual Table 4-1):
//! clause structure, φ/Ω factors and the Chapter D/E/F/G/H formulas
//! implemented here are **verified-secondary**; the Table B4.1 limits
//! for channel/tee/angle elements, the F6 slender-flange coefficient,
//! the E7 effective-area simplification and the block-shear input
//! convention are **partial**.  Every code value is GUI-editable with
//! its default shown ([`Coefficients::provenance`]).
//!
//! Scope: tension yielding/rupture (D2, Ae = U·An), block shear (J4.3,
//! only when the connection areas are entered), compression flexural
//! buckling (E3, both axes, KL/r) with a simplified E7 effective area
//! for slender elements, flexure yielding / lateral-torsional buckling
//! with Cb (F2) / flange local buckling (F3, F6 minor axis, F7 box,
//! F8 round HSS), shear (G2/G4/G5/G6 forms, Cv1, kv editable, no
//! tension-field action), combined axial + flexure (H1.1/H1.2),
//! slenderness recommendations (D1/E2 user notes: L/r ≤ 300 tension,
//! KL/r ≤ 200 compression) and a deflection-ratio check (serviceability
//! limit chosen by the user; not an AISC 360 provision).  Not modelled
//! (partial): torsional / flexural-torsional buckling (E4), single-angle
//! provisions (E5/F10), tee flexure (F9), noncompact/slender-web I
//! flexure Rpc/Rpg (F4/F5 — F2/F3 forms are used with a warning),
//! shear–moment interaction, fatigue, connections beyond J4.3 block
//! shear, frame stability / effective-length computation (Chapter C —
//! the user enters K / Lb per member).

use crate::steel_member::{MemberCheck, MemberCheckResult, MemberForces, MemberSection, ShapeKind};
use crate::time_dependent::{ParamInfo, VerificationStatus};

// ── Steel grades (ASTM, Table B4.1 note / Manual Table 2-4) ─────────────

/// One ASTM grade.  Fy/Fu in MPa (ksi × 6.894757, rounded as in the
/// material database).
#[derive(Debug, Clone, Copy)]
pub struct AiscGrade {
    pub name: &'static str,
    pub fy: f64,
    pub fu: f64,
    pub status: VerificationStatus,
}

pub const GRADES: &[AiscGrade] = &[
    AiscGrade {
        name: "A36",
        fy: 248.2, // 36 ksi
        fu: 399.9, // 58 ksi
        status: VerificationStatus::VerifiedSecondary,
    },
    AiscGrade {
        name: "A572 Gr.50",
        fy: 344.7, // 50 ksi
        fu: 448.2, // 65 ksi
        status: VerificationStatus::VerifiedSecondary,
    },
    AiscGrade {
        name: "A992",
        fy: 344.7, // 50 ksi
        fu: 448.2, // 65 ksi
        status: VerificationStatus::VerifiedSecondary,
    },
];

/// Look a grade up by name (accepts the material-database spellings
/// `A572-50`, `A572 Grade 50`, …).
pub fn grade(name: &str) -> Option<&'static AiscGrade> {
    let n = name.replace(['-', ' '], "").to_ascii_uppercase();
    GRADES.iter().find(|g| {
        g.name.replace(['-', ' ', '.'], "").to_ascii_uppercase() == n
            || (n == "A57250" && g.name == "A572 Gr.50")
    })
}

/// Elastic modulus E (MPa): 29 000 ksi.
pub const E_STEEL: f64 = 200_000.0;

// ── Coefficients (all GUI-editable) ──────────────────────────────────────

/// Editable code coefficients with provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// E (MPa), §B3.
    pub e_mpa: f64,
    /// φt tension yielding (D2(a)).
    pub phi_t_yield: f64,
    /// φt tension rupture / block shear (D2(b) / J4.3).
    pub phi_t_rupture: f64,
    /// φc compression (E1).
    pub phi_c: f64,
    /// φb flexure (F1).
    pub phi_b: f64,
    /// φv shear (G1).
    pub phi_v: f64,
    /// φv shear, rolled I with h/tw ≤ 2.24√(E/Fy) (G2.1(a)).
    pub phi_v_rolled: f64,
    /// Ωt tension yielding (D2(a)).
    pub omega_t_yield: f64,
    /// Ωt tension rupture / block shear (D2(b) / J4.3).
    pub omega_t_rupture: f64,
    /// Ωc compression (E1).
    pub omega_c: f64,
    /// Ωb flexure (F1).
    pub omega_b: f64,
    /// Ωv shear (G1).
    pub omega_v: f64,
    /// Ωv shear, rolled I case (G2.1(a)).
    pub omega_v_rolled: f64,
    /// Web plate buckling coefficient kv, unstiffened (G2.1(b)).
    pub kv: f64,
    /// Cb upper limit (F1).
    pub cb_cap: f64,
    /// LTB inelastic anchor 0.7Fy (F2.2): factor on Fy.
    pub ltb_anchor: f64,
    /// Slenderness recommendation, compression KL/r (E2 user note).
    pub kl_r_limit_comp: f64,
    /// Slenderness recommendation, tension L/r (D1 user note).
    pub l_r_limit_tens: f64,
    /// Deflection limit denominator L/n (user serviceability choice).
    pub defl_limit_den: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            e_mpa: E_STEEL,
            phi_t_yield: 0.90,
            phi_t_rupture: 0.75,
            phi_c: 0.90,
            phi_b: 0.90,
            phi_v: 0.90,
            phi_v_rolled: 1.00,
            omega_t_yield: 1.67,
            omega_t_rupture: 2.00,
            omega_c: 1.67,
            omega_b: 1.67,
            omega_v: 1.67,
            omega_v_rolled: 1.50,
            kv: 5.34,
            cb_cap: 3.0,
            ltb_anchor: 0.7,
            kl_r_limit_comp: 200.0,
            l_r_limit_tens: 300.0,
            defl_limit_den: 360.0,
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
                "AISC 360-22 §B3 (29 000 ksi)",
            ),
            p(
                "phi_t_yield",
                "φt 受拉屈服 (LRFD)",
                "",
                d.phi_t_yield,
                VerifiedSecondary,
                "AISC 360-22 D2(a)",
            ),
            p(
                "phi_t_rupture",
                "φt 受拉断裂/块剪 (LRFD)",
                "",
                d.phi_t_rupture,
                VerifiedSecondary,
                "AISC 360-22 D2(b) / J4.3",
            ),
            p(
                "phi_c",
                "φc 受压 (LRFD)",
                "",
                d.phi_c,
                VerifiedSecondary,
                "AISC 360-22 E1",
            ),
            p(
                "phi_b",
                "φb 受弯 (LRFD)",
                "",
                d.phi_b,
                VerifiedSecondary,
                "AISC 360-22 F1",
            ),
            p(
                "phi_v",
                "φv 受剪 (LRFD)",
                "",
                d.phi_v,
                VerifiedSecondary,
                "AISC 360-22 G1",
            ),
            p(
                "phi_v_rolled",
                "φv 热轧工字钢受剪 (LRFD)",
                "",
                d.phi_v_rolled,
                VerifiedSecondary,
                "AISC 360-22 G2.1(a)",
            ),
            p(
                "omega_t_yield",
                "Ωt 受拉屈服 (ASD)",
                "",
                d.omega_t_yield,
                VerifiedSecondary,
                "AISC 360-22 D2(a)",
            ),
            p(
                "omega_t_rupture",
                "Ωt 受拉断裂/块剪 (ASD)",
                "",
                d.omega_t_rupture,
                VerifiedSecondary,
                "AISC 360-22 D2(b) / J4.3",
            ),
            p(
                "omega_c",
                "Ωc 受压 (ASD)",
                "",
                d.omega_c,
                VerifiedSecondary,
                "AISC 360-22 E1",
            ),
            p(
                "omega_b",
                "Ωb 受弯 (ASD)",
                "",
                d.omega_b,
                VerifiedSecondary,
                "AISC 360-22 F1",
            ),
            p(
                "omega_v",
                "Ωv 受剪 (ASD)",
                "",
                d.omega_v,
                VerifiedSecondary,
                "AISC 360-22 G1",
            ),
            p(
                "omega_v_rolled",
                "Ωv 热轧工字钢受剪 (ASD)",
                "",
                d.omega_v_rolled,
                VerifiedSecondary,
                "AISC 360-22 G2.1(a)",
            ),
            p(
                "kv",
                "kv 腹板屈曲系数（无加劲肋）",
                "",
                d.kv,
                VerifiedSecondary,
                "AISC 360-22 G2.1(b)",
            ),
            p(
                "cb_cap",
                "Cb 上限",
                "",
                d.cb_cap,
                VerifiedSecondary,
                "AISC 360-22 F1 (Eq. F1-1)",
            ),
            p(
                "ltb_anchor",
                "侧扭屈曲锚点 ×Fy (0.7Fy)",
                "",
                d.ltb_anchor,
                VerifiedSecondary,
                "AISC 360-22 F2.2",
            ),
            p(
                "kl_r_limit_comp",
                "受压长细比建议限值 KL/r",
                "",
                d.kl_r_limit_comp,
                VerifiedSecondary,
                "AISC 360-22 E2 user note (recommendation)",
            ),
            p(
                "l_r_limit_tens",
                "受拉长细比建议限值 L/r",
                "",
                d.l_r_limit_tens,
                VerifiedSecondary,
                "AISC 360-22 D1 user note (recommendation)",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n（使用性能）",
                "",
                d.defl_limit_den,
                Partial,
                "User serviceability choice (not an AISC 360 provision; L/360 floor live load)",
            ),
        ]
    }
}

/// Design method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    Lrfd,
    Asd,
}

impl Method {
    pub fn label(self) -> &'static str {
        match self {
            Method::Lrfd => "LRFD",
            Method::Asd => "ASD",
        }
    }
    /// Available strength from nominal: φ·Rn (LRFD) or Rn/Ω (ASD).
    fn avail(self, phi: f64, omega: f64, rn: f64) -> f64 {
        match self {
            Method::Lrfd => phi * rn,
            Method::Asd => rn / omega,
        }
    }
}

// ── Classification (Table B4.1) ──────────────────────────────────────────

/// Element class for flexure (Table B4.1b) / slender-or-not for
/// compression (Table B4.1a).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ElementClass {
    Compact,
    Noncompact,
    Slender,
}

impl ElementClass {
    pub fn label(self) -> &'static str {
        match self {
            ElementClass::Compact => "compact",
            ElementClass::Noncompact => "noncompact",
            ElementClass::Slender => "slender",
        }
    }
    fn of(lambda: f64, lambda_p: f64, lambda_r: f64) -> Self {
        if lambda <= lambda_p {
            ElementClass::Compact
        } else if lambda <= lambda_r {
            ElementClass::Noncompact
        } else {
            ElementClass::Slender
        }
    }
}

/// Classification result: flexure classes + compression slenderness.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Classification {
    pub flange: ElementClass,
    pub web: ElementClass,
    /// Flange width-to-thickness λ (outstand b/tf for I).
    pub lambda_flange: f64,
    pub lambda_pf: f64,
    pub lambda_rf: f64,
    /// Web λ = h/tw (clear depth between flanges).
    pub lambda_web: f64,
    pub lambda_pw: f64,
    pub lambda_rw: f64,
    /// Compression (Table B4.1a): flange/web slender?
    pub flange_slender_comp: bool,
    pub web_slender_comp: bool,
    pub lambda_r_flange_comp: f64,
    pub lambda_r_web_comp: f64,
}

impl Classification {
    pub fn overall(&self) -> ElementClass {
        self.flange.max(self.web)
    }
    pub fn label(&self) -> String {
        format!(
            "{} (flange {}, web {})",
            self.overall().label(),
            self.flange.label(),
            self.web.label()
        )
    }
}

/// Classify per Table B4.1a (compression) and B4.1b (flexure).
/// `fy` in MPa.  Unknown plate dims → noncompact (elastic-leaning,
/// flagged by the caller).
pub fn classify(sec: &MemberSection, fy: f64, c: &Coefficients) -> Classification {
    let d = &sec.dims;
    let s = (c.e_mpa / fy).sqrt(); // √(E/Fy)
    let nan = f64::NAN;
    let (mut lf, mut lw) = (nan, nan);
    let (mut lpf, mut lrf, mut lpw, mut lrw) = (0.38 * s, 1.0 * s, 3.76 * s, 5.70 * s);
    let (mut lrf_c, mut lrw_c) = (0.56 * s, 1.49 * s);
    match sec.kind {
        ShapeKind::I | ShapeKind::Tee => {
            if d.tf > 0.0 {
                lf = ((d.b - d.tw) / 2.0).max(0.0) / d.tf;
            }
            if d.tw > 0.0 {
                lw = (d.h - 2.0 * d.tf).max(0.0) / d.tw;
            }
            if !sec.rolled {
                // Built-up flange: λr = 0.95√(kc·E/FL), FL = 0.7Fy
                // (B4.1b case 11); kc = 4/√(h/tw) ∈ [0.35, 0.76].
                let kc = if lw > 0.0 {
                    (4.0 / lw.sqrt()).clamp(0.35, 0.76)
                } else {
                    0.76
                };
                lrf = 0.95 * (kc * c.e_mpa / (0.7 * fy)).sqrt();
                lrf_c = 0.64 * (kc * c.e_mpa / fy).sqrt();
            }
        }
        ShapeKind::Channel => {
            // Flange b = full flange width (B4.1a case 1(4), partial).
            if d.tf > 0.0 {
                lf = d.b / d.tf;
            }
            if d.tw > 0.0 {
                lw = (d.h - 2.0 * d.tf).max(0.0) / d.tw;
            }
        }
        ShapeKind::Box => {
            // Flat widths: clear distances (B4.1b(d)/(e) simplified).
            if d.tf > 0.0 {
                lf = (d.b - 2.0 * d.tw).max(0.0) / d.tf;
            }
            if d.tw > 0.0 {
                lw = (d.h - 2.0 * d.tf).max(0.0) / d.tw;
            }
            lpf = 1.12 * s;
            lrf = 1.49 * s;
            lpw = 2.42 * s;
            lrw = 5.70 * s;
            lrf_c = 1.40 * s;
            lrw_c = 1.49 * s;
        }
        ShapeKind::Pipe => {
            if d.tf > 0.0 {
                lf = d.h / d.tf; // D/t
                lw = lf;
            }
            lpf = 0.07 * c.e_mpa / fy;
            lrf = 0.31 * c.e_mpa / fy;
            lpw = lpf;
            lrw = lrf;
            lrf_c = 0.11 * c.e_mpa / fy;
            lrw_c = lrf_c;
        }
        ShapeKind::Angle => {
            if d.tf > 0.0 {
                lf = d.b.max(d.h) / d.tf;
                lw = lf;
            }
            lpf = 0.54 * s;
            lrf = 0.91 * s;
            lpw = lpf;
            lrw = lrf;
            lrf_c = 0.45 * s;
            lrw_c = lrf_c;
        }
        ShapeKind::SolidRect | ShapeKind::SolidCircle => {
            lf = 0.0;
            lw = 0.0;
        }
        ShapeKind::Other => {}
    }
    let class_of = |l: f64, lp: f64, lr: f64| {
        if l.is_nan() {
            ElementClass::Noncompact
        } else {
            ElementClass::of(l, lp, lr)
        }
    };
    Classification {
        flange: class_of(lf, lpf, lrf),
        web: class_of(lw, lpw, lrw),
        lambda_flange: lf,
        lambda_pf: lpf,
        lambda_rf: lrf,
        lambda_web: lw,
        lambda_pw: lpw,
        lambda_rw: lrw,
        flange_slender_comp: lf > lrf_c,
        web_slender_comp: lw > lrw_c,
        lambda_r_flange_comp: lrf_c,
        lambda_r_web_comp: lrw_c,
    }
}

// ── Column curve (Chapter E) ─────────────────────────────────────────────

/// Critical stress Fcr (MPa) for flexural buckling, Eq. E3-2/E3-3 with
/// Fe = π²E/(KL/r)² (E3-4).  Continuous at KL/r = 4.71√(E/Fy)
/// (Fy/Fe = 2.25).
pub fn fcr_column(kl_r: f64, fy: f64, c: &Coefficients) -> f64 {
    if kl_r <= 0.0 {
        return fy;
    }
    let fe = std::f64::consts::PI.powi(2) * c.e_mpa / (kl_r * kl_r);
    if fy / fe <= 2.25 {
        0.658f64.powf(fy / fe) * fy
    } else {
        0.877 * fe
    }
}

/// Simplified E7 effective area (mm²) for slender elements: each
/// slender plate element (flange outstands, web) is reduced by the
/// E7-2/E7-3 effective-width form with Table E7.1 c1/c2 (stiffened
/// 0.18/1.31, other 0.22/1.49).  Partial simplification — the full
/// element-by-element iteration of E7 is not modelled.
pub fn effective_area_e7(sec: &MemberSection, class: &Classification, fn_: f64, fy: f64) -> f64 {
    let d = &sec.dims;
    let be = |b: f64, lambda: f64, lambda_r: f64, c1: f64, c2: f64| -> f64 {
        if lambda <= 0.0 || fn_ <= 0.0 {
            return b;
        }
        if lambda <= lambda_r * (fy / fn_).sqrt() {
            return b;
        }
        let fel = (c2 * lambda_r / lambda).powi(2) * fy;
        let r = (fel / fn_).sqrt();
        (b * (1.0 - c1 * r) * r).clamp(0.0, b)
    };
    let mut ae = sec.a;
    match sec.kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee => {
            if class.flange_slender_comp && d.tf > 0.0 {
                let out = if sec.kind == ShapeKind::Channel {
                    (d.b - d.tw).max(0.0)
                } else {
                    ((d.b - d.tw) / 2.0).max(0.0)
                };
                let n_out = if sec.kind == ShapeKind::Channel {
                    2.0
                } else {
                    4.0
                };
                let b_eff = be(
                    out,
                    class.lambda_flange,
                    class.lambda_r_flange_comp,
                    0.22,
                    1.49,
                );
                ae -= n_out * (out - b_eff) * d.tf;
            }
            if class.web_slender_comp && d.tw > 0.0 {
                let hw = (d.h - 2.0 * d.tf).max(0.0);
                let b_eff = be(hw, class.lambda_web, class.lambda_r_web_comp, 0.18, 1.31);
                ae -= (hw - b_eff) * d.tw;
            }
        }
        ShapeKind::Box => {
            if class.flange_slender_comp && d.tf > 0.0 {
                let bf = (d.b - 2.0 * d.tw).max(0.0);
                let b_eff = be(
                    bf,
                    class.lambda_flange,
                    class.lambda_r_flange_comp,
                    0.20,
                    1.38,
                );
                ae -= 2.0 * (bf - b_eff) * d.tf;
            }
            if class.web_slender_comp && d.tw > 0.0 {
                let hw = (d.h - 2.0 * d.tf).max(0.0);
                let b_eff = be(hw, class.lambda_web, class.lambda_r_web_comp, 0.20, 1.38);
                ae -= 2.0 * (hw - b_eff) * d.tw;
            }
        }
        ShapeKind::Pipe => {
            // E7-6/E7-7: Ae = [0.038E/(Fy·D/t) + 2/3]·Ag.
            let dt = class.lambda_flange;
            if dt > class.lambda_r_flange_comp && dt > 0.0 {
                let e = 200_000.0;
                ae = sec.a * (0.038 * e / (fy * dt) + 2.0 / 3.0).min(1.0);
            }
        }
        _ => {}
    }
    ae.clamp(0.0, sec.a)
}

// ── Flexure nominal strengths ────────────────────────────────────────────

/// LTB nominal moment (N·mm) for a doubly-symmetric I/channel, F2.2:
/// Lp = 1.76·r_minor·√(E/Fy), Lr and Fcr per F2-5/F2-6 (c = 1 for I;
/// channel c = (ho/2)√(I_minor/Cw), F2-8b).  Returns (Mn, Lp, Lr).
#[allow(clippy::too_many_arguments)]
pub fn mn_ltb_i(
    sec: &MemberSection,
    fy: f64,
    lb: f64,
    cb: f64,
    mp: f64,
    c: &Coefficients,
) -> (f64, f64, f64) {
    let sx = sec.s_major;
    let ry = sec.r_minor();
    let lp = 1.76 * ry * (c.e_mpa / fy).sqrt();
    if lb <= lp || lb <= 0.0 {
        return (mp, lp, lp);
    }
    let ho = (sec.dims.h - sec.dims.tf).max(1.0);
    let cw = if sec.cw > 0.0 {
        sec.cw
    } else {
        sec.i_minor * ho * ho / 4.0
    };
    let rts = ((sec.i_minor * cw).sqrt() / sx.max(1.0)).sqrt();
    let cc = if sec.kind == ShapeKind::Channel && cw > 0.0 {
        (ho / 2.0) * (sec.i_minor / cw).sqrt()
    } else {
        1.0
    };
    let j = sec.j;
    let a = j * cc / (sx * ho);
    let lr = 1.95
        * rts
        * (c.e_mpa / (c.ltb_anchor * fy))
        * (a + (a * a + 6.76 * (c.ltb_anchor * fy / c.e_mpa).powi(2)).sqrt()).sqrt();
    let mn = if lb <= lr {
        let m = cb * (mp - (mp - c.ltb_anchor * fy * sx) * (lb - lp) / (lr - lp).max(1.0));
        m.min(mp)
    } else {
        let lbr = lb / rts.max(1.0);
        let fcr = cb * std::f64::consts::PI.powi(2) * c.e_mpa / (lbr * lbr)
            * (1.0 + 0.078 * a * lbr * lbr).sqrt();
        (fcr * sx).min(mp)
    };
    (mn.max(0.0), lp, lr)
}

/// Flange local buckling nominal moment (N·mm), F3.2 (compact web):
/// noncompact interpolation Mp → 0.7Fy·Sx, slender Mn = 0.9E·kc·Sx/λ².
pub fn mn_flb_i(
    sec: &MemberSection,
    class: &Classification,
    fy: f64,
    mp: f64,
    c: &Coefficients,
) -> f64 {
    match class.flange {
        ElementClass::Compact => mp,
        ElementClass::Noncompact => {
            let t = (class.lambda_flange - class.lambda_pf)
                / (class.lambda_rf - class.lambda_pf).max(1e-9);
            mp - (mp - c.ltb_anchor * fy * sec.s_major) * t.clamp(0.0, 1.0)
        }
        ElementClass::Slender => {
            let kc = if class.lambda_web > 0.0 {
                (4.0 / class.lambda_web.sqrt()).clamp(0.35, 0.76)
            } else {
                0.76
            };
            0.9 * c.e_mpa * kc * sec.s_major / class.lambda_flange.powi(2)
        }
    }
}

/// Box/HSS flexure (F7): yielding, flange local buckling and LTB about
/// the major axis.  Returns (Mn, governing label).
pub fn mn_box(
    sec: &MemberSection,
    class: &Classification,
    fy: f64,
    lb: f64,
    cb: f64,
    c: &Coefficients,
) -> (f64, &'static str) {
    let mp = fy * sec.z_or_s_major();
    let mut mn = mp;
    let mut gov = "yielding (F7.1)";
    // Flange local buckling F7.2.
    let mn_flb = match class.flange {
        ElementClass::Compact => mp,
        ElementClass::Noncompact => {
            let t = (class.lambda_flange - class.lambda_pf)
                / (class.lambda_rf - class.lambda_pf).max(1e-9);
            mp - (mp - fy * sec.s_major) * t.clamp(0.0, 1.0)
        }
        ElementClass::Slender => {
            // Effective flange width be (F7-4/F7-5 form, box 0.34) and
            // Se approximated by scaling S with be/b (partial).
            let lam = class.lambda_flange;
            let be_ratio = if lam > 0.0 {
                (1.92 / lam * (c.e_mpa / fy).sqrt() * (1.0 - 0.34 / lam * (c.e_mpa / fy).sqrt()))
                    .clamp(0.0, 1.0)
            } else {
                1.0
            };
            fy * sec.s_major * be_ratio
        }
    };
    if mn_flb < mn {
        mn = mn_flb;
        gov = "flange local buckling (F7.2)";
    }
    // Web local buckling F7.3 (noncompact interpolation; slender web
    // Rpg not modelled — elastic cap with warning by the caller).
    if class.web == ElementClass::Noncompact {
        let t =
            (class.lambda_web - class.lambda_pw) / (class.lambda_rw - class.lambda_pw).max(1e-9);
        let m = mp - (mp - fy * sec.s_major) * t.clamp(0.0, 1.0);
        if m < mn {
            mn = m;
            gov = "web local buckling (F7.3)";
        }
    }
    // LTB F7.4 (major axis only; square sections exempt in practice
    // because Lp is large — applied as written).
    let r = sec.r_minor();
    if lb > 0.0 && sec.j > 0.0 && mp > 0.0 {
        let lp = 0.13 * c.e_mpa * r * (sec.j * sec.a).sqrt() / mp;
        let lr = 2.0 * c.e_mpa * r * (sec.j * sec.a).sqrt() / (c.ltb_anchor * fy * sec.s_major);
        let m = if lb <= lp {
            mp
        } else if lb <= lr {
            (cb * (mp - (mp - c.ltb_anchor * fy * sec.s_major) * (lb - lp) / (lr - lp).max(1.0)))
                .min(mp)
        } else {
            (2.0 * c.e_mpa * cb * (sec.j * sec.a).sqrt() / (lb / r)).min(mp)
        };
        if m < mn {
            mn = m;
            gov = "lateral-torsional buckling (F7.4)";
        }
    }
    (mn.max(0.0), gov)
}

/// Round HSS flexure (F8): Mp, noncompact / slender reductions.
pub fn mn_pipe(sec: &MemberSection, class: &Classification, fy: f64, c: &Coefficients) -> f64 {
    let mp = fy * sec.z_or_s_major();
    let dt = class.lambda_flange;
    match class.flange {
        ElementClass::Compact => mp,
        ElementClass::Noncompact => ((0.021 * c.e_mpa / dt.max(1.0) + fy) * sec.s_major).min(mp),
        ElementClass::Slender => {
            let fcr = 0.33 * c.e_mpa / dt.max(1.0);
            fcr * sec.s_major
        }
    }
}

/// Minor-axis flexure (F6): Mp = min(Fy·Zy, 1.6Fy·Sy), flange local
/// buckling interpolation / slender Fcr = 0.7E/λ² (λ = bf/(2tf);
/// coefficient partial).
pub fn mn_minor(sec: &MemberSection, class: &Classification, fy: f64, c: &Coefficients) -> f64 {
    let mp = (fy * sec.z_or_s_minor()).min(1.6 * fy * sec.s_minor);
    match class.flange {
        ElementClass::Compact => mp,
        ElementClass::Noncompact => {
            let t = (class.lambda_flange - class.lambda_pf)
                / (class.lambda_rf - class.lambda_pf).max(1e-9);
            mp - (mp - c.ltb_anchor * fy * sec.s_minor) * t.clamp(0.0, 1.0)
        }
        ElementClass::Slender => {
            let fcr = 0.7 * c.e_mpa / class.lambda_flange.powi(2);
            (fcr * sec.s_minor).min(mp)
        }
    }
}

/// Shear buckling coefficient Cv1 (G2-3/G2-4 + third branch G2-11
/// form): 1.0 / 1.10√(kvE/Fy)/(h/tw) / 1.51kvE/((h/tw)²Fy).
pub fn cv1(h_tw: f64, fy: f64, c: &Coefficients) -> f64 {
    if h_tw <= 0.0 {
        return 1.0;
    }
    let lim = (c.kv * c.e_mpa / fy).sqrt();
    if h_tw <= 1.10 * lim {
        1.0
    } else if h_tw <= 1.37 * lim {
        1.10 * lim / h_tw
    } else {
        1.51 * c.kv * c.e_mpa / (h_tw * h_tw * fy)
    }
}

/// Cb from the moment diagram (Eq. F1-1):
/// Cb = 12.5Mmax/(2.5Mmax + 3MA + 4MB + 3MC), quarter-point moments
/// reconstructed from a quadratic through (i, mid, j).  Capped.
pub fn cb_from_moments(m_i: f64, m_mid: f64, m_j: f64, c: &Coefficients) -> f64 {
    let q = |t: f64| {
        // Quadratic Lagrange through t = 0, 0.5, 1.
        m_i * (2.0 * t * t - 3.0 * t + 1.0)
            + m_mid * (-4.0 * t * t + 4.0 * t)
            + m_j * (2.0 * t * t - t)
    };
    let mmax = [0.0, 0.25, 0.5, 0.75, 1.0]
        .iter()
        .map(|&t| q(t).abs())
        .fold(0.0f64, f64::max);
    if mmax <= 0.0 {
        return 1.0;
    }
    let cb =
        12.5 * mmax / (2.5 * mmax + 3.0 * q(0.25).abs() + 4.0 * q(0.5).abs() + 3.0 * q(0.75).abs());
    cb.clamp(1.0, c.cb_cap)
}

// ── Member check ─────────────────────────────────────────────────────────

/// Design parameters of one member (lengths in mm, already include K).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberParams {
    /// Effective length for major-axis buckling KLx (mm).
    pub kl_major: f64,
    /// Effective length for minor-axis buckling KLy (mm).
    pub kl_minor: f64,
    /// Lateral unbraced length Lb (mm).
    pub lb: f64,
    /// Member length L (mm) for the tension slenderness recommendation.
    pub length: f64,
    /// Cb (already capped / overridden by the caller).
    pub cb: f64,
    /// Shear-lag factor U (Table D3.1); Ae = U·An.
    pub u_shear_lag: f64,
    /// Block-shear areas (mm²); all zero = not checked.
    pub block_anv: f64,
    pub block_ant: f64,
    pub block_agv: f64,
    /// Ubs (1.0 uniform / 0.5 non-uniform tension stress).
    pub block_ubs: f64,
    /// Class override for flexure; `None` = auto from Table B4.1b.
    pub class_override: Option<ElementClass>,
}

/// Check one member.  `fy`/`fu` in MPa, `defl_ratio` the optional
/// |δ|/L under the serviceability combination.
#[allow(clippy::too_many_arguments)]
pub fn check_member(
    sec: &MemberSection,
    par: &MemberParams,
    f: &MemberForces,
    fy: f64,
    fu: f64,
    method: Method,
    defl_ratio: Option<f64>,
    c: &Coefficients,
) -> MemberCheckResult {
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    let mut class = classify(sec, fy, c);
    if let Some(o) = par.class_override {
        class.flange = o;
        class.web = o;
    }
    if sec.dims.h <= 0.0 || sec.dims.tf <= 0.0 {
        warnings.push("plate dimensions unknown: classification assumed noncompact (partial)");
    }
    if sec.z_major <= 0.0 {
        warnings.push("plastic modulus unknown: Mp uses the elastic modulus S (partial)");
    }
    let d = &sec.dims;
    let tension = f.n > 0.0;

    // ── Tension (Chapter D) / block shear (J4.3) ──
    let mut pc_tension = f64::INFINITY;
    if tension {
        let pn_y = fy * sec.a;
        let avail_y = method.avail(c.phi_t_yield, c.omega_t_yield, pn_y);
        pc_tension = pc_tension.min(avail_y);
        checks.push(MemberCheck::new(
            "aisc.tension_yielding",
            "Tension yielding",
            "D2(a)",
            0,
            f.n,
            avail_y,
            vec![("Pn (N)", pn_y), ("Ag (mm²)", sec.a)],
        ));
        let ae = par.u_shear_lag.clamp(0.0, 1.0) * sec.a_net;
        let pn_r = fu * ae;
        let avail_r = method.avail(c.phi_t_rupture, c.omega_t_rupture, pn_r);
        pc_tension = pc_tension.min(avail_r);
        checks.push(MemberCheck::new(
            "aisc.tension_rupture",
            "Tension rupture",
            "D2(b)",
            0,
            f.n,
            avail_r,
            vec![("Pn (N)", pn_r), ("Ae (mm²)", ae), ("U", par.u_shear_lag)],
        ));
        if par.block_anv > 0.0 && par.block_ant > 0.0 {
            // Rn = 0.6FuAnv + UbsFuAnt ≤ 0.6FyAgv + UbsFuAnt (J4-5).
            let rn = (0.6 * fu * par.block_anv + par.block_ubs * fu * par.block_ant)
                .min(0.6 * fy * par.block_agv + par.block_ubs * fu * par.block_ant);
            let avail = method.avail(c.phi_t_rupture, c.omega_t_rupture, rn);
            pc_tension = pc_tension.min(avail);
            checks.push(MemberCheck::new(
                "aisc.block_shear",
                "Block shear rupture",
                "J4.3",
                0,
                f.n,
                avail,
                vec![("Rn (N)", rn), ("Ubs", par.block_ubs)],
            ));
        }
    }

    // ── Compression (Chapter E) ──
    let kl_r_major = par.kl_major / sec.r_major().max(1.0);
    let kl_r_minor = par.kl_minor / sec.r_minor().max(1.0);
    let kl_r = kl_r_major.max(kl_r_minor);
    let fcr = fcr_column(kl_r, fy, c);
    let slender_comp = class.flange_slender_comp || class.web_slender_comp;
    let ae_comp = if slender_comp {
        warnings.push("slender elements in compression: simplified E7 effective area (partial)");
        effective_area_e7(sec, &class, fcr, fy)
    } else {
        sec.a
    };
    let pn_c = fcr * ae_comp;
    let pc_comp = method.avail(c.phi_c, c.omega_c, pn_c);
    if !tension && f.n < 0.0 {
        checks.push(MemberCheck::new(
            "aisc.compression",
            "Compression (flexural buckling)",
            "E3",
            1,
            -f.n,
            pc_comp,
            vec![
                ("KL/r major", kl_r_major),
                ("KL/r minor", kl_r_minor),
                ("Fcr (MPa)", fcr),
                ("Ae (mm²)", ae_comp),
                ("Pn (N)", pn_c),
            ],
        ));
    }
    if matches!(
        sec.kind,
        ShapeKind::Channel | ShapeKind::Tee | ShapeKind::Angle
    ) {
        warnings.push(
            "torsional / flexural-torsional buckling (E4) and single-angle provisions (E5) not modelled (partial)",
        );
    }

    // ── Flexure (Chapter F) ──
    let mp_major = fy * sec.z_or_s_major();
    let (mn_major, flex_gov) = match sec.kind {
        ShapeKind::I | ShapeKind::Channel => {
            if class.web != ElementClass::Compact {
                warnings.push(
                    "noncompact/slender web: F4/F5 Rpc/Rpg not modelled, F2/F3 forms used (partial)",
                );
            }
            let (mn_ltb, lp, lr) = mn_ltb_i(sec, fy, par.lb, par.cb, mp_major, c);
            let mn_flb = mn_flb_i(sec, &class, fy, mp_major, c);
            let _ = (lp, lr);
            if mn_ltb <= mn_flb && mn_ltb < mp_major {
                (mn_ltb, "lateral-torsional buckling (F2.2)")
            } else if mn_flb < mp_major {
                (mn_flb, "flange local buckling (F3.2)")
            } else {
                (mp_major, "yielding (F2.1)")
            }
        }
        ShapeKind::Box => mn_box(sec, &class, fy, par.lb, par.cb, c),
        ShapeKind::Pipe => (
            mn_pipe(sec, &class, fy, c),
            "yielding / local buckling (F8)",
        ),
        ShapeKind::SolidRect | ShapeKind::SolidCircle => (
            (fy * sec.z_or_s_major()).min(1.5 * fy * sec.s_major),
            "yielding (F11, LTB partial)",
        ),
        _ => {
            warnings
                .push("tee/angle/other flexure (F9/F10) not modelled: elastic Mn = Fy·S (partial)");
            (fy * sec.s_major, "elastic (partial)")
        }
    };
    let mc_major = method.avail(c.phi_b, c.omega_b, mn_major);
    if f.m_major != 0.0 {
        let (mn_ltb, lp, lr) = if matches!(sec.kind, ShapeKind::I | ShapeKind::Channel) {
            mn_ltb_i(sec, fy, par.lb, par.cb, mp_major, c)
        } else {
            (mn_major, 0.0, 0.0)
        };
        checks.push(MemberCheck::new(
            "aisc.flexure_major",
            "Flexure, major axis",
            "F2/F3",
            2,
            f.m_major,
            mc_major,
            vec![
                ("Mp (N·mm)", mp_major),
                ("Mn (N·mm)", mn_major),
                ("Mn LTB (N·mm)", mn_ltb),
                ("Lp (mm)", lp),
                ("Lr (mm)", lr),
                ("Lb (mm)", par.lb),
                ("Cb", par.cb),
            ],
        ));
        let _ = flex_gov;
    }
    let mn_minor = mn_minor(sec, &class, fy, c);
    let mc_minor = method.avail(c.phi_b, c.omega_b, mn_minor);
    if f.m_minor != 0.0 {
        checks.push(MemberCheck::new(
            "aisc.flexure_minor",
            "Flexure, minor axis",
            "F6",
            2,
            f.m_minor,
            mc_minor,
            vec![("Mn (N·mm)", mn_minor)],
        ));
    }

    // ── Shear (Chapter G) ──
    if f.v_major != 0.0 {
        let (vn, phi_v, omega_v, clause, cv) = shear_major(sec, &class, fy, c);
        let avail = method.avail(phi_v, omega_v, vn);
        checks.push(MemberCheck::new(
            "aisc.shear_major",
            "Shear, major axis",
            clause,
            3,
            f.v_major,
            avail,
            vec![("Vn (N)", vn), ("Cv1", cv), ("h/tw", class.lambda_web)],
        ));
    }
    if f.v_minor != 0.0 {
        // G6 form: flanges as unstiffened elements, kv = 1.2 (partial).
        let aw = if sec.aw_minor > 0.0 {
            sec.aw_minor
        } else {
            2.0 * d.b * d.tf
        };
        let lam = if d.tf > 0.0 { d.b / (2.0 * d.tf) } else { 0.0 };
        let mut cc = *c;
        cc.kv = 1.2;
        let cv = cv1(lam, fy, &cc);
        let vn = 0.6 * fy * aw * cv;
        let avail = method.avail(c.phi_v, c.omega_v, vn);
        checks.push(MemberCheck::new(
            "aisc.shear_minor",
            "Shear, minor axis",
            "G6",
            3,
            f.v_minor,
            avail,
            vec![("Vn (N)", vn), ("Cv", cv)],
        ));
    }

    // ── Combined axial + flexure (Chapter H) ──
    let pr = f.n.abs();
    let pc = if tension { pc_tension } else { pc_comp };
    if pr > 0.0 && (f.m_major != 0.0 || f.m_minor != 0.0) && pc.is_finite() && pc > 0.0 {
        let a = pr / pc;
        let m = f.m_major.abs() / mc_major.max(1.0) + f.m_minor.abs() / mc_minor.max(1.0);
        let (value, clause) = if a >= 0.2 {
            (a + 8.0 / 9.0 * m, "H1-1a")
        } else {
            (a / 2.0 + m, "H1-1b")
        };
        checks.push(MemberCheck::interaction(
            "aisc.combined",
            "Combined axial + flexure",
            clause,
            4,
            value,
            vec![("Pr/Pc", a), ("Mr/Mc sum", m), ("Pc (N)", pc)],
        ));
    }

    // ── Slenderness recommendation + deflection ──
    if tension {
        let l_r = par.length / sec.r_minor().min(sec.r_major()).max(1.0);
        checks.push(MemberCheck::new(
            "aisc.slenderness",
            "Slenderness L/r (recommendation)",
            "D1 note",
            5,
            l_r,
            c.l_r_limit_tens,
            vec![("L/r", l_r)],
        ));
    } else if f.n < 0.0 {
        checks.push(MemberCheck::new(
            "aisc.slenderness",
            "Slenderness KL/r (recommendation)",
            "E2 note",
            5,
            kl_r,
            c.kl_r_limit_comp,
            vec![("KL/r", kl_r)],
        ));
    }
    if let Some(dr) = defl_ratio {
        checks.push(MemberCheck::new(
            "aisc.deflection",
            "Deflection limit",
            "SLS (user)",
            5,
            dr,
            1.0 / c.defl_limit_den,
            vec![("|δ|/L", dr), ("L/n", c.defl_limit_den)],
        ));
    }

    MemberCheckResult {
        class_label: class.label(),
        checks,
        warnings,
    }
}

/// Major-axis shear nominal strength: (Vn, φv, Ωv, clause, Cv1).
fn shear_major(
    sec: &MemberSection,
    class: &Classification,
    fy: f64,
    c: &Coefficients,
) -> (f64, f64, f64, &'static str, f64) {
    let d = &sec.dims;
    match sec.kind {
        ShapeKind::Box => {
            // G4: Aw = 2·h·t (flat wall), kv = 5.
            let aw = if sec.aw_major > 0.0 {
                sec.aw_major
            } else {
                2.0 * (d.h - 2.0 * d.tf).max(0.0) * d.tw
            };
            let mut cc = *c;
            cc.kv = 5.0;
            let cv = cv1(class.lambda_web, fy, &cc);
            (0.6 * fy * aw * cv, c.phi_v, c.omega_v, "G4", cv)
        }
        ShapeKind::Pipe => {
            // G5: Vn = Fcr·Ag/2 (Lv = member length unknown here;
            // second branch only — partial).
            let dt = class.lambda_flange.max(1.0);
            let fcr = (0.78 * c.e_mpa / dt.powf(1.5)).min(0.6 * fy);
            (
                fcr * sec.a / 2.0,
                c.phi_v,
                c.omega_v,
                "G5",
                fcr / (0.6 * fy),
            )
        }
        _ => {
            // G2: Aw = d·tw (overall depth), Cv1 with kv.
            let aw = if sec.aw_major > 0.0 {
                sec.aw_major
            } else if d.h > 0.0 && d.tw > 0.0 {
                d.h * d.tw
            } else {
                sec.a * 0.4
            };
            let cv = cv1(class.lambda_web, fy, c);
            let rolled_i = sec.rolled
                && sec.kind == ShapeKind::I
                && class.lambda_web <= 2.24 * (c.e_mpa / fy).sqrt();
            if rolled_i {
                (
                    0.6 * fy * aw,
                    c.phi_v_rolled,
                    c.omega_v_rolled,
                    "G2.1(a)",
                    1.0,
                )
            } else {
                (0.6 * fy * aw * cv, c.phi_v, c.omega_v, "G2.1(b)", cv)
            }
        }
    }
}

#[cfg(test)]
#[path = "aisc360_tests.rs"]
mod tests;
