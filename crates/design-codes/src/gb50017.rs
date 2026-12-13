//! GB 50017-2017 《钢结构设计标准》 steel member design checks (Civil NX
//! *Design › Steel Design*, legacy-rewrite round 1, 2026-12).
//!
//! Pure functions on one member section and one set of internal forces;
//! the app collects forces from the analysis combinations and loops over
//! members and design positions (i / mid / j).
//!
//! **Units:** mm, N, MPa (= N/mm²), N·mm.  **Axes follow GB 50017:** `x`
//! is the strong axis (bending in the web plane, moment `Mx`), `y` the
//! weak axis.  The caller maps member-local values onto this convention
//! (member `Iy` = GB `Ix`, member `Iz` = GB `Iy`, member `My` = GB `Mx`,
//! member `Mz` = GB `My`, member `Vz` = the web-plane shear `V`).
//! Axial force `N` is **tension positive**.
//!
//! Verification status (checked 2026-12-13 against the published standard
//! text at yuanlin8.com 建标库 and Bentley STAAD.Pro GB 50017-2017
//! verification examples): clause structure and most formulas are
//! verified / verified-secondary; several table bodies could only be
//! obtained from secondary sources or memory and are marked **partial**
//! in [`Coefficients::provenance`] — Table 4.4.1 (Q420 band 2),
//! Table 3.5.1 (compression-bending web S1/S2/S4 functions, pipe
//! classes), Table 7.2.1-1/-2 (buckling-curve classification body),
//! Table D.0.5 (c/d coefficients, back-checked against φ table values),
//! Table C.0.1 (βb), C.0.5 coefficient, §6.2.4 limit form, §8.2.1
//! βmx/βtx sub-cases, Tables 7.4.6/7.4.7 and B.1.1 bodies.  Every such
//! value is GUI-editable with its code default shown.
//!
//! Scope of this round: axial tension/compression strength (§7.1),
//! axial-compression overall stability (§7.2.1, Appendix D curves a–d),
//! flexural strength (§6.1.1/6.1.2), shear (§6.1.3), overall flexural
//! stability (§6.2.2/6.2.3, Appendix C.0.1 + C.0.5 + box exemption
//! §6.2.4), combined tension/compression + bending strength (§8.1.1)
//! and compression-bending stability in/out of plane (§8.2.1, biaxial
//! §8.2.5 form), slenderness limits (§7.4.6/7.4.7 defaults) and a
//! deflection-ratio check (Appendix B default limit).  Not modelled
//! (partial): effective-section / post-buckling strength (§7.3, §6.4,
//! §8.4 — S5 sections are flagged and checked elastically), torsional /
//! flexural-torsional equivalent slenderness (§7.2.2 λz/λyz),
//! single-angle eccentricity (§7.6), fatigue, connections, plastic
//! design, frame effective-length computation (Appendix E — the user
//! enters K / l0 per member).

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_PARTIAL: &str = "GB 50017-2017 table body from secondary sources / memory — re-check against the printed standard";

// ── Steel grades (Table 4.4.1 / 4.4.8) ───────────────────────────────────

/// One thickness band of Table 4.4.1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GradeBand {
    /// Upper thickness bound (mm, inclusive).
    pub t_max: f64,
    /// Yield strength fy for the band (MPa).
    pub fy: f64,
    /// Tension/compression/bending design strength f (MPa).
    pub f: f64,
    /// Shear design strength fv (MPa).
    pub fv: f64,
}

/// One steel grade of Table 4.4.1.
#[derive(Debug, Clone, Copy)]
pub struct SteelGrade {
    pub name: &'static str,
    /// Nominal yield point (MPa, t ≤ 16 mm).
    pub fy_nominal: f64,
    /// Minimum tensile strength fu (MPa).
    pub fu: f64,
    /// End-bearing design strength fce (MPa, thickness independent).
    pub fce: f64,
    pub bands: &'static [GradeBand],
    pub status: VerificationStatus,
}

const fn band(t_max: f64, fy: f64, f: f64, fv: f64) -> GradeBand {
    GradeBand { t_max, fy, f, fv }
}

/// Table 4.4.1 grades.  Q345 is the GB 50017-2017 name (GB/T 1591-2018
/// renamed the grade Q355; same row is used for both names by the app).
pub const GRADES: &[SteelGrade] = &[
    SteelGrade {
        name: "Q235",
        fy_nominal: 235.0,
        fu: 370.0,
        fce: 325.0,
        bands: &[
            band(16.0, 235.0, 215.0, 125.0),
            band(40.0, 225.0, 205.0, 120.0),
            band(60.0, 215.0, 200.0, 115.0),
            band(100.0, 205.0, 190.0, 110.0),
        ],
        status: VerificationStatus::VerifiedSecondary,
    },
    SteelGrade {
        name: "Q345",
        fy_nominal: 345.0,
        fu: 470.0,
        fce: 400.0,
        bands: &[
            band(16.0, 345.0, 305.0, 175.0),
            band(40.0, 335.0, 295.0, 170.0),
            band(63.0, 325.0, 290.0, 165.0),
            band(80.0, 315.0, 280.0, 160.0),
            band(100.0, 305.0, 270.0, 155.0),
        ],
        status: VerificationStatus::VerifiedSecondary,
    },
    SteelGrade {
        name: "Q390",
        fy_nominal: 390.0,
        fu: 490.0,
        fce: 415.0,
        bands: &[
            band(16.0, 390.0, 345.0, 200.0),
            band(40.0, 370.0, 330.0, 190.0),
            band(63.0, 350.0, 310.0, 180.0),
            band(80.0, 330.0, 295.0, 170.0),
            band(100.0, 330.0, 295.0, 170.0),
        ],
        status: VerificationStatus::VerifiedSecondary,
    },
    SteelGrade {
        name: "Q420",
        fy_nominal: 420.0,
        fu: 520.0,
        fce: 440.0,
        bands: &[
            band(16.0, 420.0, 375.0, 215.0),
            // f = 355 not directly seen in an accessible copy (partial).
            band(40.0, 400.0, 355.0, 205.0),
            band(63.0, 380.0, 320.0, 185.0),
            band(80.0, 360.0, 305.0, 175.0),
            band(100.0, 360.0, 305.0, 175.0),
        ],
        status: VerificationStatus::Partial,
    },
    SteelGrade {
        name: "Q460",
        fy_nominal: 460.0,
        fu: 550.0,
        fce: 470.0,
        bands: &[
            band(16.0, 460.0, 410.0, 235.0),
            band(40.0, 440.0, 390.0, 225.0),
            band(63.0, 420.0, 355.0, 205.0),
            band(80.0, 400.0, 340.0, 195.0),
            band(100.0, 400.0, 340.0, 195.0),
        ],
        status: VerificationStatus::Partial,
    },
];

/// Look a grade up by name (`Q355` maps to the Q345 row).
pub fn grade(name: &str) -> Option<&'static SteelGrade> {
    let name = if name == "Q355" { "Q345" } else { name };
    GRADES.iter().find(|g| g.name == name)
}

impl SteelGrade {
    /// Band for plate thickness `t` (mm); beyond the table the last band.
    pub fn band(&self, t: f64) -> GradeBand {
        self.bands
            .iter()
            .find(|b| t <= b.t_max)
            .copied()
            .unwrap_or(*self.bands.last().unwrap())
    }
    /// Steel grade correction factor εk = √(235/fy) (§2.2, nominal fy).
    pub fn eps_k(&self) -> f64 {
        (235.0 / self.fy_nominal).sqrt()
    }
}

/// Elastic modulus E (MPa), Table 4.4.8.
pub const E_STEEL: f64 = 206_000.0;

// ── Coefficients (all GUI-editable) ──────────────────────────────────────

/// Editable code coefficients with provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// γx, I-section strong axis, class S1–S3 (§6.1.2).
    pub gamma_x_i: f64,
    /// γy, I-section weak axis, class S1–S3 (§6.1.2).
    pub gamma_y_i: f64,
    /// γx = γy, box section, class S1–S3 (§6.1.2).
    pub gamma_box: f64,
    /// γ for other sections meeting S3 (Table 8.1.1, simplified).
    pub gamma_other: f64,
    /// φb correction φb' = a − b/φb for φb > 0.6 (Eq. C.0.1-7): a.
    pub phi_b_corr_a: f64,
    /// φb correction coefficient b.
    pub phi_b_corr_b: f64,
    /// C.0.5 approximate φb denominator (λy²/44000 · fy/235).
    pub phi_b_approx_den: f64,
    /// §6.2.4 box exemption: h/b0 limit.
    pub box_exempt_h_b0: f64,
    /// §6.2.4 box exemption: l1/b0 ≤ k·(235/fy).
    pub box_exempt_l1_b0: f64,
    /// η section influence factor, closed sections (§8.2.1).
    pub eta_closed: f64,
    /// N'Ex = π²EA/(k·λx²) denominator factor (§8.2.1-2).
    pub nex_factor: f64,
    /// Net-section fracture limit factor ×fu (§7.1.1-2).
    pub net_fracture: f64,
    /// Allowable slenderness, compression members (Table 7.4.6 default:
    /// main members).
    pub lambda_allow_comp: f64,
    /// Allowable slenderness, tension members (Table 7.4.7 default).
    pub lambda_allow_tens: f64,
    /// Deflection limit denominator L/n (Appendix B Table B.1.1 default:
    /// floor main beam [vT] = l/400).
    pub defl_limit_den: f64,
    /// βb default (Table C.0.1; pure bending 1.0) — per-member override.
    pub beta_b_default: f64,
    /// βmx / βtx default when end moments are unavailable (0.65+0.35·M2/M1
    /// is computed from end moments; this caps/floors nothing, it is the
    /// value used for a member checked at midspan only).
    pub beta_m_default: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            gamma_x_i: 1.05,
            gamma_y_i: 1.20,
            gamma_box: 1.05,
            gamma_other: 1.05,
            phi_b_corr_a: 1.07,
            phi_b_corr_b: 0.282,
            phi_b_approx_den: 44_000.0,
            box_exempt_h_b0: 6.0,
            box_exempt_l1_b0: 95.0,
            eta_closed: 0.7,
            nex_factor: 1.1,
            net_fracture: 0.7,
            lambda_allow_comp: 150.0,
            lambda_allow_tens: 300.0,
            defl_limit_den: 400.0,
            beta_b_default: 1.0,
            beta_m_default: 1.0,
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
                "gamma_x_i",
                "γx 工字形强轴 (S1–S3)",
                "",
                d.gamma_x_i,
                Verified,
                "GB 50017-2017 §6.1.2",
            ),
            p(
                "gamma_y_i",
                "γy 工字形弱轴 (S1–S3)",
                "",
                d.gamma_y_i,
                Verified,
                "GB 50017-2017 §6.1.2",
            ),
            p(
                "gamma_box",
                "γ 箱形截面 (S1–S3)",
                "",
                d.gamma_box,
                Verified,
                "GB 50017-2017 §6.1.2",
            ),
            p(
                "gamma_other",
                "γ 其他截面 (满足 S3)",
                "",
                d.gamma_other,
                Partial,
                "GB 50017-2017 Table 8.1.1 (simplified to one value)",
            ),
            p(
                "phi_b_corr_a",
                "φb 修正 a (φb′=a−b/φb)",
                "",
                d.phi_b_corr_a,
                VerifiedSecondary,
                "GB 50017-2017 Eq. (C.0.1-7)",
            ),
            p(
                "phi_b_corr_b",
                "φb 修正 b",
                "",
                d.phi_b_corr_b,
                VerifiedSecondary,
                "GB 50017-2017 Eq. (C.0.1-7)",
            ),
            p(
                "phi_b_approx_den",
                "C.0.5 近似 φb 分母",
                "",
                d.phi_b_approx_den,
                Partial,
                SRC_PARTIAL,
            ),
            p(
                "box_exempt_h_b0",
                "箱形梁免算 h/b0 限值",
                "",
                d.box_exempt_h_b0,
                Verified,
                "GB 50017-2017 §6.2.4",
            ),
            p(
                "box_exempt_l1_b0",
                "箱形梁免算 l1/b0 系数",
                "",
                d.box_exempt_l1_b0,
                Partial,
                "GB 50017-2017 §6.2.4 (limit form partial)",
            ),
            p(
                "eta_closed",
                "η 闭口截面影响系数",
                "",
                d.eta_closed,
                Verified,
                "GB 50017-2017 §8.2.1",
            ),
            p(
                "nex_factor",
                "N′Ex 分母系数",
                "",
                d.nex_factor,
                Partial,
                "GB 50017-2017 Eq. (8.2.1-2)",
            ),
            p(
                "net_fracture",
                "净截面断裂限值 ×fu",
                "",
                d.net_fracture,
                VerifiedSecondary,
                "GB 50017-2017 Eq. (7.1.1-2)",
            ),
            p(
                "lambda_allow_comp",
                "受压容许长细比 (主要构件)",
                "",
                d.lambda_allow_comp,
                Partial,
                "GB 50017-2017 Table 7.4.6 (body partial; 150 = main members)",
            ),
            p(
                "lambda_allow_tens",
                "受拉容许长细比",
                "",
                d.lambda_allow_tens,
                Partial,
                "GB 50017-2017 Table 7.4.7 (body partial)",
            ),
            p(
                "defl_limit_den",
                "挠度限值 L/n (楼盖主梁)",
                "",
                d.defl_limit_den,
                Partial,
                "GB 50017-2017 Appendix B Table B.1.1 (body partial)",
            ),
            p(
                "beta_b_default",
                "βb 默认 (纯弯曲)",
                "",
                d.beta_b_default,
                Partial,
                "GB 50017-2017 Table C.0.1 (body partial; pure bending 1.0)",
            ),
            p(
                "beta_m_default",
                "βmx/βtx 默认",
                "",
                d.beta_m_default,
                Partial,
                "GB 50017-2017 §8.2.1 (sub-cases partial)",
            ),
        ]
    }
}

// ── Section classification (Table 3.5.1) ─────────────────────────────────

/// Plate width-to-thickness class S1–S5 (§3.5.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SectionClass {
    S1,
    S2,
    S3,
    S4,
    S5,
}

impl SectionClass {
    pub fn label(self) -> &'static str {
        match self {
            SectionClass::S1 => "S1",
            SectionClass::S2 => "S2",
            SectionClass::S3 => "S3",
            SectionClass::S4 => "S4",
            SectionClass::S5 => "S5",
        }
    }
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            1 => SectionClass::S1,
            2 => SectionClass::S2,
            3 => SectionClass::S3,
            4 => SectionClass::S4,
            5 => SectionClass::S5,
            _ => return None,
        })
    }
    pub fn to_u8(self) -> u8 {
        self as u8 + 1
    }
    /// Plastic development allowed (γ > 1) for S1–S3 (§6.1.2/§8.1.1).
    pub fn plastic(self) -> bool {
        self <= SectionClass::S3
    }
}

/// Section shape family for classification / curve selection / γ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShapeKind {
    /// Doubly-symmetric I / H (rolled or welded).
    I,
    /// Rectangular box.
    Box,
    Channel,
    Angle,
    Tee,
    Pipe,
    SolidRect,
    SolidCircle,
    /// Value / PSC / unknown: elastic checks only, class S4 assumed.
    Other,
}

impl ShapeKind {
    pub fn label(self) -> &'static str {
        match self {
            ShapeKind::I => "I/H",
            ShapeKind::Box => "Box",
            ShapeKind::Channel => "Channel",
            ShapeKind::Angle => "Angle",
            ShapeKind::Tee => "Tee",
            ShapeKind::Pipe => "Pipe",
            ShapeKind::SolidRect => "Solid rectangle",
            ShapeKind::SolidCircle => "Solid round",
            ShapeKind::Other => "Other",
        }
    }
    pub fn closed(self) -> bool {
        matches!(self, ShapeKind::Box | ShapeKind::Pipe)
    }
}

/// Plate dimensions (mm) needed for classification.  Zero = unknown.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlateDims {
    pub h: f64,
    pub b: f64,
    pub tw: f64,
    pub tf: f64,
}

impl PlateDims {
    /// Thickest plate (mm) — Table 4.4.1 thickness for axial members.
    pub fn t_max(&self) -> f64 {
        self.tw.max(self.tf)
    }
}

/// Classification result with the governing plate ratios.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Classification {
    pub class: SectionClass,
    /// Flange outstand ratio b/tf (I) or b0/t (box); NaN when n/a.
    pub flange_ratio: f64,
    /// Web ratio h0/tw; NaN when n/a.
    pub web_ratio: f64,
    /// S3 limits (×εk already applied) for display.
    pub flange_limit_s3: f64,
    pub web_limit_s3: f64,
}

fn class_of(ratio: f64, limits: [f64; 4]) -> SectionClass {
    if ratio <= limits[0] {
        SectionClass::S1
    } else if ratio <= limits[1] {
        SectionClass::S2
    } else if ratio <= limits[2] {
        SectionClass::S3
    } else if ratio <= limits[3] {
        SectionClass::S4
    } else {
        SectionClass::S5
    }
}

/// Classify a section per Table 3.5.1.  `alpha0` is the web stress
/// gradient (σmax−σmin)/σmax, compression positive, clamped to [0, 2];
/// 2 = pure bending, 0 = uniform compression.  Flange limits and the S3
/// web function are verified-secondary; S1/S2/S4 web functions and pipe
/// limits are partial (see module docs).
pub fn classify(kind: ShapeKind, d: &PlateDims, alpha0: f64, eps_k: f64) -> Classification {
    let a0 = alpha0.clamp(0.0, 2.0);
    let nan = f64::NAN;
    match kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee => {
            // Flange outstand: I/Tee (b−tw)/2, channel b−tw (approx).
            let outstand = if kind == ShapeKind::Channel {
                (d.b - d.tw).max(0.0)
            } else {
                ((d.b - d.tw) / 2.0).max(0.0)
            };
            let fr = if d.tf > 0.0 { outstand / d.tf } else { nan };
            let h0 = (d.h - 2.0 * d.tf).max(0.0);
            let wr = if d.tw > 0.0 { h0 / d.tw } else { nan };
            let fl = [9.0, 11.0, 13.0, 15.0].map(|v| v * eps_k);
            // Web limits as functions of α0.  At α0 = 2 (pure bending)
            // these give 65/72/93/124 εk (Table 3.5.1 bending row);
            // S3 = (40+18α0^1.5)εk is the verified-secondary form, the
            // others are fitted through the bending row (partial).
            let wl = [
                (33.0 + 13.0 * a0.powf(1.3)) * eps_k,
                (38.0 + 13.5 * a0.powf(1.35)) * eps_k,
                (40.0 + 18.0 * a0.powf(1.5)) * eps_k,
                (55.0 + 24.5 * a0.powf(1.5)) * eps_k,
            ];
            let fc = if fr.is_nan() {
                SectionClass::S4
            } else {
                class_of(fr, fl)
            };
            // Uniform compression (α0 ≈ 0): web local buckling is governed
            // by §7.3 (λ-dependent), not Table 3.5.1 — cap at S4 (partial).
            let wc = if wr.is_nan() || a0 <= 0.01 {
                SectionClass::S4
            } else {
                class_of(wr, wl)
            };
            Classification {
                class: fc.max(wc),
                flange_ratio: fr,
                web_ratio: wr,
                flange_limit_s3: fl[2],
                web_limit_s3: wl[2],
            }
        }
        ShapeKind::Box => {
            let b0 = (d.b - 2.0 * d.tw).max(0.0);
            let h0 = (d.h - 2.0 * d.tf).max(0.0);
            let fr = if d.tf > 0.0 { b0 / d.tf } else { nan };
            let wr = if d.tw > 0.0 { h0 / d.tw } else { nan };
            let fl = [30.0, 35.0, 40.0, 45.0].map(|v| v * eps_k);
            let wl = [
                (33.0 + 13.0 * a0.powf(1.3)) * eps_k,
                (38.0 + 13.5 * a0.powf(1.35)) * eps_k,
                (40.0 + 18.0 * a0.powf(1.5)) * eps_k,
                (55.0 + 24.5 * a0.powf(1.5)) * eps_k,
            ];
            let fc = if fr.is_nan() {
                SectionClass::S4
            } else {
                class_of(fr, fl)
            };
            let wc = if wr.is_nan() || a0 <= 0.01 {
                SectionClass::S4
            } else {
                class_of(wr, wl)
            };
            Classification {
                class: fc.max(wc),
                flange_ratio: fr,
                web_ratio: wr,
                flange_limit_s3: fl[2],
                web_limit_s3: wl[2],
            }
        }
        ShapeKind::Pipe => {
            // D/t limits ≈ 50/70/90/100 εk² (partial).
            let r = if d.tf > 0.0 { d.h / d.tf } else { nan };
            let e2 = eps_k * eps_k;
            let lim = [50.0, 70.0, 90.0, 100.0].map(|v| v * e2);
            Classification {
                class: if r.is_nan() {
                    SectionClass::S4
                } else {
                    class_of(r, lim)
                },
                flange_ratio: r,
                web_ratio: nan,
                flange_limit_s3: lim[2],
                web_limit_s3: nan,
            }
        }
        ShapeKind::Angle => {
            // Leg outstand b/t; S3 ≈ 13εk like an I flange (partial).
            let r = if d.tf > 0.0 { d.b.max(d.h) / d.tf } else { nan };
            let lim = [9.0, 11.0, 13.0, 15.0].map(|v| v * eps_k);
            Classification {
                class: if r.is_nan() {
                    SectionClass::S4
                } else {
                    class_of(r, lim)
                },
                flange_ratio: r,
                web_ratio: nan,
                flange_limit_s3: lim[2],
                web_limit_s3: nan,
            }
        }
        ShapeKind::SolidRect | ShapeKind::SolidCircle => Classification {
            class: SectionClass::S1,
            flange_ratio: nan,
            web_ratio: nan,
            flange_limit_s3: nan,
            web_limit_s3: nan,
        },
        ShapeKind::Other => Classification {
            class: SectionClass::S4,
            flange_ratio: nan,
            web_ratio: nan,
            flange_limit_s3: nan,
            web_limit_s3: nan,
        },
    }
}

// ── Buckling curves (Appendix D) ─────────────────────────────────────────

/// Column buckling curve a/b/c/d (Table 7.2.1 / Appendix D).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BucklingCurve {
    A,
    B,
    C,
    D,
}

impl BucklingCurve {
    pub fn label(self) -> &'static str {
        match self {
            BucklingCurve::A => "a",
            BucklingCurve::B => "b",
            BucklingCurve::C => "c",
            BucklingCurve::D => "d",
        }
    }
    pub fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => BucklingCurve::A,
            1 => BucklingCurve::B,
            2 => BucklingCurve::C,
            3 => BucklingCurve::D,
            _ => return None,
        })
    }
    /// Table D.0.5 coefficients (α1, α2, α3).  a/b verified-secondary;
    /// c/d partial (back-checked: λ=100 Q235 φc≈0.463, φd≈0.345).
    fn alpha(self) -> (f64, f64, f64) {
        match self {
            BucklingCurve::A => (0.41, 0.986, 0.152),
            BucklingCurve::B => (0.65, 0.965, 0.300),
            BucklingCurve::C => (0.73, 1.216, 0.302),
            BucklingCurve::D => (1.35, 1.375, 0.432),
        }
    }
}

/// Normalized slenderness λn = (λ/π)·√(fy/E).
pub fn lambda_n(lambda: f64, fy: f64) -> f64 {
    lambda / std::f64::consts::PI * (fy / E_STEEL).sqrt()
}

/// Stability coefficient φ from Eq. (D.0.5).
pub fn phi(curve: BucklingCurve, lambda: f64, fy: f64) -> f64 {
    let ln = lambda_n(lambda, fy);
    let (a1, a2, a3) = curve.alpha();
    if ln <= 0.215 {
        (1.0 - a1 * ln * ln).min(1.0)
    } else {
        let s = a2 + a3 * ln + ln * ln;
        ((s - (s * s - 4.0 * ln * ln).max(0.0).sqrt()) / (2.0 * ln * ln)).clamp(0.0, 1.0)
    }
}

/// Default buckling curves (strong x, weak y) per Table 7.2.1-1/-2
/// general rules (partial — table body not fully verified; GUI override
/// per member).  `rolled` = hot-rolled section, `flame_cut` = welded
/// flange with flame-cut edges, `t` = thickest plate (mm).
pub fn default_curves(
    kind: ShapeKind,
    rolled: bool,
    flame_cut: bool,
    b_over_h: f64,
    t: f64,
    grade_name: &str,
) -> (BucklingCurve, BucklingCurve) {
    use BucklingCurve::*;
    if t >= 40.0 {
        // Table 7.2.1-2: classes drop, d appears (partial simplification).
        return match kind {
            ShapeKind::Pipe => (B, B),
            ShapeKind::Box => (C, C),
            _ => (C, D),
        };
    }
    match kind {
        ShapeKind::Pipe => (A, A),
        ShapeKind::Box => {
            // b* class: Q235 → c, others → b.
            let c = if grade_name == "Q235" { C } else { B };
            (c, c)
        }
        ShapeKind::I => {
            if rolled {
                if b_over_h > 0.8 {
                    (B, C) // wide-flange H (verified example)
                } else {
                    (A, B)
                }
            } else if flame_cut {
                (B, B)
            } else {
                (B, C)
            }
        }
        ShapeKind::Channel | ShapeKind::Angle | ShapeKind::Tee => (B, B),
        _ => (C, C),
    }
}

// ── Overall flexural stability φb (Appendix C) ───────────────────────────

/// φb correction for φb > 0.6 (Eq. C.0.1-7), capped at 1.0.
pub fn phi_b_corrected(phi_b: f64, c: &Coefficients) -> f64 {
    if phi_b > 0.6 {
        (c.phi_b_corr_a - c.phi_b_corr_b / phi_b).min(1.0)
    } else {
        phi_b
    }
}

/// φb for a doubly-symmetric welded I / rolled H simply supported beam,
/// Eq. (C.0.1-1) with ηb = 0.  `l1` = lateral support spacing of the
/// compression flange (mm), `iy` weak-axis radius (mm), `a` area (mm²),
/// `h` depth (mm), `wx` strong-axis modulus (mm³), `t1` compression
/// flange thickness (mm).
#[allow(clippy::too_many_arguments)]
pub fn phi_b_i_beam(
    beta_b: f64,
    l1: f64,
    iy: f64,
    a: f64,
    h: f64,
    wx: f64,
    t1: f64,
    fy: f64,
    c: &Coefficients,
) -> f64 {
    if l1 <= 0.0 || iy <= 0.0 || wx <= 0.0 || h <= 0.0 {
        return 1.0;
    }
    let lam_y = l1 / iy;
    let raw = beta_b * 4320.0 / (lam_y * lam_y)
        * (a * h / wx)
        * (1.0 + (lam_y * t1 / (4.4 * h)).powi(2)).sqrt()
        * (235.0 / fy);
    phi_b_corrected(raw, c)
}

/// C.0.5 approximate φb for uniform bending, I-section (partial coeff).
pub fn phi_b_approx(l1: f64, iy: f64, fy: f64, c: &Coefficients) -> f64 {
    if l1 <= 0.0 || iy <= 0.0 {
        return 1.0;
    }
    let lam_y = l1 / iy;
    (1.07 - lam_y * lam_y / c.phi_b_approx_den * (fy / 235.0)).clamp(0.0, 1.0)
}

// ── Member check ─────────────────────────────────────────────────────────

/// Section properties in GB axes (mm units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionProps {
    pub kind: ShapeKind,
    pub dims: PlateDims,
    pub a: f64,
    /// Net area (mm²); = a when no holes.
    pub a_net: f64,
    pub ix: f64,
    pub iy: f64,
    /// Strong-axis modulus, compression-flange side (mm³).
    pub wx1: f64,
    /// Strong-axis modulus, other side (mm³).
    pub wx2: f64,
    pub wy: f64,
    /// First moment at neutral axis for shear S (mm³); 0 = unknown
    /// (shear check then uses the web-area approximation, flagged).
    pub s_na: f64,
    pub j: f64,
}

impl SectionProps {
    pub fn rx(&self) -> f64 {
        (self.ix / self.a).sqrt()
    }
    pub fn ry(&self) -> f64 {
        (self.iy / self.a).sqrt()
    }
}

/// Design parameters of one member (effective lengths already include K).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberParams {
    /// In-plane (strong-axis buckling) effective length l0x (mm).
    pub l0x: f64,
    /// Out-of-plane effective length l0y (mm).
    pub l0y: f64,
    /// Lateral support spacing of compression flange l1 (mm) for φb.
    pub l1: f64,
    pub curve_x: BucklingCurve,
    pub curve_y: BucklingCurve,
    /// Equivalent moment factors (§8.2.1).
    pub beta_mx: f64,
    pub beta_tx: f64,
    pub beta_my: f64,
    pub beta_ty: f64,
    /// βb (Table C.0.1).
    pub beta_b: f64,
    /// Class override; `None` = auto from Table 3.5.1.
    pub class_override: Option<SectionClass>,
    /// Compression flange laterally restrained (§6.2.1 exemption).
    pub flange_restrained: bool,
    /// Member type for slenderness limit: 0 main, 1 other/support.
    pub member_type: u8,
}

/// Internal forces at one design position (N tension +, moments N·mm).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Forces {
    pub n: f64,
    pub mx: f64,
    pub my: f64,
    /// Web-plane shear V (N).
    pub v: f64,
}

/// One check outcome.
#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub kind: CheckKind,
    /// Demand / capacity ratio (≤ 1 passes).
    pub ratio: f64,
    /// Demand stress (MPa) or slenderness / deflection ratio value.
    pub demand: f64,
    /// Capacity stress (MPa) or limit value.
    pub capacity: f64,
    /// Key intermediate values for the report, `(symbol, value)`.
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
    /// §7.1.1-1 axial tension / §7.1.2 compression strength.
    AxialStrength,
    /// §7.1.1-2 net-section fracture.
    NetFracture,
    /// §7.2.1 axial compression overall stability.
    AxialStability,
    /// §6.1.1 flexural strength.
    BendingStrength,
    /// §6.1.3 shear strength.
    ShearStrength,
    /// §6.2.2/6.2.3 overall flexural stability.
    BendingStability,
    /// §8.1.1 combined axial + bending strength.
    CombinedStrength,
    /// §8.2.1-1 in-plane compression-bending stability.
    CombinedInPlane,
    /// §8.2.1-3 out-of-plane compression-bending stability.
    CombinedOutPlane,
    /// §7.4.6/7.4.7 slenderness limit.
    Slenderness,
    /// Appendix B deflection limit.
    Deflection,
}

impl CheckKind {
    pub const ALL: [CheckKind; 11] = [
        CheckKind::AxialStrength,
        CheckKind::NetFracture,
        CheckKind::AxialStability,
        CheckKind::BendingStrength,
        CheckKind::ShearStrength,
        CheckKind::BendingStability,
        CheckKind::CombinedStrength,
        CheckKind::CombinedInPlane,
        CheckKind::CombinedOutPlane,
        CheckKind::Slenderness,
        CheckKind::Deflection,
    ];
    pub fn label(self) -> &'static str {
        match self {
            CheckKind::AxialStrength => "Axial strength",
            CheckKind::NetFracture => "Net-section fracture",
            CheckKind::AxialStability => "Axial compression stability",
            CheckKind::BendingStrength => "Flexural strength",
            CheckKind::ShearStrength => "Shear strength",
            CheckKind::BendingStability => "Overall flexural stability",
            CheckKind::CombinedStrength => "Combined axial + bending strength",
            CheckKind::CombinedInPlane => "Compression-bending stability (in-plane)",
            CheckKind::CombinedOutPlane => "Compression-bending stability (out-of-plane)",
            CheckKind::Slenderness => "Slenderness limit",
            CheckKind::Deflection => "Deflection limit",
        }
    }
    pub fn clause(self) -> &'static str {
        match self {
            CheckKind::AxialStrength => "7.1.1-1",
            CheckKind::NetFracture => "7.1.1-2",
            CheckKind::AxialStability => "7.2.1",
            CheckKind::BendingStrength => "6.1.1",
            CheckKind::ShearStrength => "6.1.3",
            CheckKind::BendingStability => "6.2.2",
            CheckKind::CombinedStrength => "8.1.1",
            CheckKind::CombinedInPlane => "8.2.1-1",
            CheckKind::CombinedOutPlane => "8.2.1-3",
            CheckKind::Slenderness => "7.4.6/7.4.7",
            CheckKind::Deflection => "App. B",
        }
    }
    /// Map group index for the viewport colour map.
    pub fn group(self) -> u8 {
        match self {
            CheckKind::AxialStrength | CheckKind::NetFracture => 0,
            CheckKind::AxialStability => 1,
            CheckKind::BendingStrength | CheckKind::ShearStrength => 2,
            CheckKind::BendingStability => 3,
            CheckKind::CombinedStrength
            | CheckKind::CombinedInPlane
            | CheckKind::CombinedOutPlane => 4,
            CheckKind::Slenderness | CheckKind::Deflection => 5,
        }
    }
}

/// Result of checking one member under one force set.
#[derive(Debug, Clone, PartialEq)]
pub struct MemberResult {
    pub class: SectionClass,
    pub classification: Classification,
    pub checks: Vec<Check>,
    /// Warnings (S5 effective section not modelled, shear approximation…).
    pub warnings: Vec<&'static str>,
}

impl MemberResult {
    pub fn governing(&self) -> Option<&Check> {
        self.checks
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
    }
}

/// γx, γy for the section class (§6.1.2 / §8.1.1).
pub fn gammas(kind: ShapeKind, class: SectionClass, c: &Coefficients) -> (f64, f64) {
    if !class.plastic() {
        return (1.0, 1.0);
    }
    match kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee => (c.gamma_x_i, c.gamma_y_i),
        ShapeKind::Box => (c.gamma_box, c.gamma_box),
        _ => (c.gamma_other, c.gamma_other),
    }
}

/// Check one member.  `f`, `fv`, `fy` are the design values for the
/// governing plate thickness (MPa), `fu` the tensile strength,
/// `eps_k` the grade correction factor, `defl_ratio` the optional
/// |δ|/L under the serviceability combination.
#[allow(clippy::too_many_arguments)]
pub fn check_member(
    sec: &SectionProps,
    par: &MemberParams,
    fc: &Forces,
    f: f64,
    fv: f64,
    fy: f64,
    fu: f64,
    eps_k: f64,
    defl_ratio: Option<f64>,
    c: &Coefficients,
) -> MemberResult {
    let mut warnings = Vec::new();
    // Web stress gradient α0 from N and Mx (compression positive).
    let sig_n = -fc.n / sec.a; // compression +
    let sig_m = if sec.wx1 > 0.0 {
        fc.mx.abs() / sec.wx1
    } else {
        0.0
    };
    let (smax, smin) = (sig_n + sig_m, sig_n - sig_m);
    let alpha0 = if smax > 0.0 {
        ((smax - smin) / smax).clamp(0.0, 2.0)
    } else {
        2.0
    };
    let classification = classify(sec.kind, &sec.dims, alpha0, eps_k);
    let class = par.class_override.unwrap_or(classification.class);
    if class == SectionClass::S5 {
        warnings.push("S5 section: effective-section / post-buckling strength (§7.3/§6.4/§8.4) not modelled; checked elastically");
    }
    let (gx, gy) = gammas(sec.kind, class, c);
    let lam_x = if sec.rx() > 0.0 {
        par.l0x / sec.rx()
    } else {
        0.0
    };
    let lam_y = if sec.ry() > 0.0 {
        par.l0y / sec.ry()
    } else {
        0.0
    };
    let phi_x = phi(par.curve_x, lam_x, fy);
    let phi_y = phi(par.curve_y, lam_y, fy);
    let nc = (-fc.n).max(0.0); // compression magnitude
    let nt = fc.n.max(0.0);
    let mut checks = Vec::new();
    let mut push = |kind, demand, capacity, detail| {
        checks.push(Check {
            kind,
            ratio: if capacity > 0.0 {
                demand / capacity
            } else {
                f64::INFINITY
            },
            demand,
            capacity,
            detail,
        });
    };

    // §7.1.1-1 / §7.1.2 axial strength (gross section).
    if fc.n != 0.0 {
        push(
            CheckKind::AxialStrength,
            fc.n.abs() / sec.a,
            f,
            vec![("N(kN)", fc.n / 1e3), ("A(mm2)", sec.a)],
        );
    }
    // §7.1.1-2 net-section fracture (tension, holes present).
    if nt > 0.0 && sec.a_net < sec.a {
        push(
            CheckKind::NetFracture,
            nt / sec.a_net,
            c.net_fracture * fu,
            vec![("An(mm2)", sec.a_net), ("fu", fu)],
        );
    }
    // §7.2.1 axial compression stability.
    if nc > 0.0 {
        let (phi_min, lam_gov) = if phi_x <= phi_y {
            (phi_x, lam_x)
        } else {
            (phi_y, lam_y)
        };
        push(
            CheckKind::AxialStability,
            nc / (phi_min * sec.a),
            f,
            vec![
                ("λx", lam_x),
                ("λy", lam_y),
                ("φx", phi_x),
                ("φy", phi_y),
                ("λ", lam_gov),
            ],
        );
    }
    // §6.1.1 flexural strength.
    if fc.mx != 0.0 || fc.my != 0.0 {
        let s = fc.mx.abs() / (gx * sec.wx1) + fc.my.abs() / (gy * sec.wy);
        push(
            CheckKind::BendingStrength,
            s,
            f,
            vec![
                ("γx", gx),
                ("γy", gy),
                ("Mx(kN·m)", fc.mx / 1e6),
                ("My(kN·m)", fc.my / 1e6),
            ],
        );
    }
    // §6.1.3 shear strength τ = V·S/(Ix·tw).
    if fc.v != 0.0 {
        let tw = sec.dims.tw;
        let tau = if sec.s_na > 0.0 && tw > 0.0 && sec.ix > 0.0 {
            fc.v.abs() * sec.s_na / (sec.ix * tw)
        } else if tw > 0.0 && sec.dims.h > 0.0 {
            warnings.push("shear: first moment S unknown, τ ≈ V/(h·tw) approximation");
            fc.v.abs() / (sec.dims.h * tw)
        } else {
            warnings.push("shear: web thickness unknown, check skipped");
            0.0
        };
        if tau > 0.0 {
            push(
                CheckKind::ShearStrength,
                tau,
                fv,
                vec![("V(kN)", fc.v / 1e3), ("S(mm3)", sec.s_na)],
            );
        }
    }
    // φb for overall flexural stability.
    let phi_b = if par.flange_restrained {
        1.0
    } else if sec.kind == ShapeKind::Box {
        // §6.2.4 exemption.
        let b0 = (sec.dims.b - 2.0 * sec.dims.tw).max(1.0);
        if sec.dims.h / b0 <= c.box_exempt_h_b0 && par.l1 / b0 <= c.box_exempt_l1_b0 * (235.0 / fy)
        {
            1.0
        } else {
            phi_b_approx(par.l1, sec.ry(), fy, c)
        }
    } else if sec.kind.closed() {
        1.0
    } else {
        phi_b_i_beam(
            par.beta_b,
            par.l1,
            sec.ry(),
            sec.a,
            sec.dims.h,
            sec.wx1,
            sec.dims.tf,
            fy,
            c,
        )
    };
    // §6.2.2 / §6.2.3 overall flexural stability (pure bending part;
    // combined case is §8.2.1-3 below).
    if fc.mx != 0.0 && nc == 0.0 {
        let s = fc.mx.abs() / (phi_b * sec.wx1) + fc.my.abs() / (gy * sec.wy);
        push(
            CheckKind::BendingStability,
            s,
            f,
            vec![("φb", phi_b), ("l1(mm)", par.l1)],
        );
    }
    // §8.1.1 combined strength.
    if fc.n != 0.0 && (fc.mx != 0.0 || fc.my != 0.0) {
        let s = fc.n.abs() / sec.a_net + fc.mx.abs() / (gx * sec.wx1) + fc.my.abs() / (gy * sec.wy);
        push(
            CheckKind::CombinedStrength,
            s,
            f,
            vec![("γx", gx), ("γy", gy)],
        );
    }
    // §8.2.1 compression-bending stability.
    if nc > 0.0 && (fc.mx != 0.0 || fc.my != 0.0) {
        let nex = std::f64::consts::PI.powi(2) * E_STEEL * sec.a
            / (c.nex_factor * lam_x.max(1.0).powi(2));
        let amp = (1.0 - 0.8 * nc / nex).max(0.05);
        // In-plane (8.2.1-1) + weak-axis moment term (§8.2.5 form,
        // φby = 1 for the weak-axis plane).
        let eta = if sec.kind.closed() { c.eta_closed } else { 1.0 };
        let s_in = nc / (phi_x * sec.a)
            + par.beta_mx * fc.mx.abs() / (gx * sec.wx1 * amp)
            + eta * par.beta_ty * fc.my.abs() / sec.wy;
        push(
            CheckKind::CombinedInPlane,
            s_in,
            f,
            vec![
                ("φx", phi_x),
                ("λx", lam_x),
                ("βmx", par.beta_mx),
                ("N′Ex(kN)", nex / 1e3),
            ],
        );
        // Out-of-plane (8.2.1-3) + weak-axis term.
        let s_out = nc / (phi_y * sec.a)
            + eta * par.beta_tx * fc.mx.abs() / (phi_b * sec.wx1)
            + par.beta_my * fc.my.abs() / (gy * sec.wy);
        push(
            CheckKind::CombinedOutPlane,
            s_out,
            f,
            vec![
                ("φy", phi_y),
                ("λy", lam_y),
                ("φb", phi_b),
                ("βtx", par.beta_tx),
                ("η", eta),
            ],
        );
    }
    // §7.4.6/7.4.7 slenderness limit.
    {
        let lam = lam_x.max(lam_y);
        let allow = if nc > 0.0 || fc.n == 0.0 {
            // Table 7.4.6: main 150, other/support 200 (partial body).
            if par.member_type == 0 {
                c.lambda_allow_comp
            } else {
                200.0
            }
        } else if par.member_type == 0 {
            c.lambda_allow_tens
        } else {
            350.0
        };
        push(
            CheckKind::Slenderness,
            lam,
            allow,
            vec![("λx", lam_x), ("λy", lam_y)],
        );
    }
    // Appendix B deflection.
    if let Some(dr) = defl_ratio {
        push(
            CheckKind::Deflection,
            dr,
            1.0 / c.defl_limit_den,
            vec![("|δ|/L", dr), ("L/n", c.defl_limit_den)],
        );
    }

    MemberResult {
        class,
        classification,
        checks,
        warnings,
    }
}

/// Equivalent moment factor β = 0.65 + 0.35·M2/M1 for a member without
/// transverse load (§8.2.1, partial sub-cases).  The caller passes the
/// two end moments signed so that **single curvature gives M2/M1 > 0**
/// (M1 = larger absolute end moment, M2 = smaller).
pub fn beta_from_end_moments(m_a: f64, m_b: f64) -> f64 {
    let (big, small) = if m_a.abs() >= m_b.abs() {
        (m_a, m_b)
    } else {
        (m_b, m_a)
    };
    if big == 0.0 {
        return 1.0;
    }
    let ratio = (small / big).clamp(-1.0, 1.0);
    (0.65 + 0.35 * ratio).clamp(0.3, 1.0)
}

#[cfg(test)]
#[path = "gb50017_tests.rs"]
mod tests;
