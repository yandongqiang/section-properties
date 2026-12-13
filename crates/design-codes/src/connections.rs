//! Steel connection checks: GB 50017-2017 Chapter 11 (fillet welds,
//! butt welds, ordinary bolts, high-strength friction-type bolts) and
//! ANSI/AISC 360 Chapter J basics (fillet weld metal, bolt shear /
//! tension / bearing) — Civil NX *Design › Connection Design*,
//! legacy-rewrite round 4, 2026-12; legacy-main reference only.
//!
//! Pure functions on one member-end connection and one force set
//! (N tension +, V shear, M moment; units N, N·mm, mm, MPa).  The
//! connection layout is summarised by the user (weld size / lengths,
//! bolt diameter / count / shear planes); bolt-group eccentricity and
//! prying beyond the stated interaction formulas are not modelled.
//!
//! Verification status (checked 2026-12-13 against secondary sources):
//! weld/bolt strength tables and the Chapter 11 / Chapter J formulas
//! are **verified-secondary** where reprinted consistently, **partial**
//! where single-source (labelled in GUI/report).  Every code value is
//! GUI-editable with its default shown
//! ([`GbConnCoefficients::provenance`],
//! [`AiscConnCoefficients::provenance`]).
//!
//! Not modelled: weld-group torsion/bending beyond the axial+shear+
//! moment stress superposition stated per kind, end-plate / base-plate
//! design, block shear (already in the AISC member round), fatigue,
//! seismic connection detailing (deferred explicitly).

use crate::steel_member::MemberCheck;
use crate::time_dependent::{ParamInfo, VerificationStatus};

/// Forces at the connection (member end): axial N (tension +),
/// shear V (resultant), moment M (major-axis).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ConnForces {
    pub n: f64,
    pub v: f64,
    pub m: f64,
}

/// Connection kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConnKind {
    FilletWeld,
    ButtWeld,
    OrdinaryBolts,
    FrictionBolts,
}

impl ConnKind {
    pub const ALL: [ConnKind; 4] = [
        ConnKind::FilletWeld,
        ConnKind::ButtWeld,
        ConnKind::OrdinaryBolts,
        ConnKind::FrictionBolts,
    ];
    pub fn label(self) -> &'static str {
        match self {
            ConnKind::FilletWeld => "Fillet weld",
            ConnKind::ButtWeld => "Butt weld (complete penetration)",
            ConnKind::OrdinaryBolts => "Ordinary bolts",
            ConnKind::FrictionBolts => "High-strength friction bolts",
        }
    }
    pub fn from_u8(v: u8) -> ConnKind {
        ConnKind::ALL[(v as usize).min(3)]
    }
}

/// User-summarised connection layout.  Fields not used by a kind are
/// ignored.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConnLayout {
    pub kind: ConnKind,
    /// Fillet weld leg size hf (mm).
    pub weld_size: f64,
    /// Total fillet weld length along the force (side welds, mm);
    /// effective length deducts end craters per coefficient.
    pub weld_len_side: f64,
    /// Total frontal (transverse) fillet weld length (mm).
    pub weld_len_front: f64,
    /// Butt weld: plate thickness t and weld length lw (mm);
    /// lw = 0 → user gives area via `butt_area`.
    pub butt_t: f64,
    pub butt_len: f64,
    /// Bolt diameter d (mm) and count.
    pub bolt_d: f64,
    pub bolt_count: u32,
    /// Shear planes per bolt nv.
    pub shear_planes: f64,
    /// Connected plate thickness for bearing Σt (mm), min side.
    pub bearing_t: f64,
    /// Clear distance lc for AISC bearing (mm); 0 = use 2.4dt cap only.
    pub clear_dist: f64,
    /// Friction surfaces nf.
    pub friction_surfaces: f64,
}

impl Default for ConnLayout {
    fn default() -> Self {
        Self {
            kind: ConnKind::FilletWeld,
            weld_size: 6.0,
            weld_len_side: 200.0,
            weld_len_front: 0.0,
            butt_t: 10.0,
            butt_len: 200.0,
            bolt_d: 20.0,
            bolt_count: 4,
            shear_planes: 1.0,
            bearing_t: 10.0,
            clear_dist: 0.0,
            friction_surfaces: 1.0,
        }
    }
}

fn check(
    kind: &'static str,
    label: &'static str,
    clause: &'static str,
    demand: f64,
    capacity: f64,
    detail: Vec<(&'static str, f64)>,
) -> MemberCheck {
    // group 0 = connection (single map group in the GUI)
    MemberCheck::new(kind, label, clause, 0, demand, capacity, detail)
}

// ── GB 50017-2017 Chapter 11 ─────────────────────────────────────────────

/// Weld metal / steel grade row (GB 50017 Tables 4.4.5/4.4.6 style):
/// fillet ffw, butt tension ftw (grade I/II), butt compression fcw,
/// butt shear fvw, bolt bearing fcb (MPa).
#[derive(Debug, Clone, Copy)]
pub struct GbConnSteel {
    pub name: &'static str,
    pub electrode: &'static str,
    pub ffw: f64,
    pub ftw: f64,
    pub ftw_grade3: f64,
    pub fcw: f64,
    pub fvw: f64,
    pub fcb: f64,
    pub status: VerificationStatus,
}

#[allow(clippy::too_many_arguments)]
const fn gs(
    name: &'static str,
    electrode: &'static str,
    ffw: f64,
    ftw: f64,
    ftw_grade3: f64,
    fcw: f64,
    fvw: f64,
    fcb: f64,
) -> GbConnSteel {
    GbConnSteel {
        name,
        electrode,
        ffw,
        ftw,
        ftw_grade3,
        fcw,
        fvw,
        fcb,
        // ffw verified-secondary (Table 4.4.5 reprints); butt-weld and
        // bearing values partial (2003-edition table / single source —
        // re-check against GB 50017-2017 Tables 4.4.5/4.4.6).
        status: VerificationStatus::Partial,
    }
}

pub const GB_CONN_STEELS: &[GbConnSteel] = &[
    gs("Q235", "E43", 160.0, 215.0, 185.0, 215.0, 125.0, 305.0),
    gs("Q345", "E50", 200.0, 310.0, 265.0, 310.0, 180.0, 385.0),
    gs("Q390", "E50", 200.0, 350.0, 300.0, 350.0, 205.0, 415.0),
    gs("Q420", "E55", 220.0, 380.0, 325.0, 380.0, 220.0, 440.0),
    gs("Q460", "E55", 220.0, 410.0, 350.0, 410.0, 235.0, 470.0),
];

pub fn gb_conn_steel(name: &str) -> Option<&'static GbConnSteel> {
    GB_CONN_STEELS.iter().find(|g| g.name == name)
}

/// Ordinary bolt grade row: shear fvb / tension ftb (MPa).
#[derive(Debug, Clone, Copy)]
pub struct GbBoltGrade {
    pub name: &'static str,
    pub fvb: f64,
    pub ftb: f64,
    pub status: VerificationStatus,
}

pub const GB_BOLT_GRADES: &[GbBoltGrade] = &[
    GbBoltGrade {
        name: "4.6",
        fvb: 140.0,
        ftb: 170.0,
        status: VerificationStatus::Partial,
    },
    GbBoltGrade {
        name: "4.8",
        fvb: 130.0,
        ftb: 160.0,
        status: VerificationStatus::Partial,
    },
    GbBoltGrade {
        name: "5.6",
        fvb: 190.0,
        ftb: 210.0,
        status: VerificationStatus::Partial,
    },
    GbBoltGrade {
        name: "8.8",
        fvb: 320.0,
        ftb: 400.0,
        status: VerificationStatus::Partial,
    },
];

pub fn gb_bolt_grade(name: &str) -> Option<&'static GbBoltGrade> {
    GB_BOLT_GRADES.iter().find(|g| g.name == name)
}

/// High-strength bolt pretension P (kN) by grade and diameter (mm).
/// Returns None outside the tabulated diameters (partial).
pub fn gb_pretension_kn(grade: &str, d: f64) -> Option<f64> {
    // (M16, M20, M22, M24, M27, M30)
    let row: [f64; 6] = match grade {
        "8.8" => [80.0, 125.0, 150.0, 175.0, 230.0, 280.0],
        "10.9" => [100.0, 155.0, 190.0, 225.0, 290.0, 355.0],
        _ => return None,
    };
    let ds = [16.0, 20.0, 22.0, 24.0, 27.0, 30.0];
    ds.iter().position(|x| (x - d).abs() < 0.01).map(|i| row[i])
}

/// GB connection editable coefficients.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GbConnCoefficients {
    /// Frontal fillet weld strength increase βf (static load 1.22).
    pub beta_f: f64,
    /// Throat factor he = 0.7·hf.
    pub throat_factor: f64,
    /// End-crater deduction per weld end, in multiples of hf (1.0).
    pub crater_hf: f64,
    /// Side-weld length above which the αf reduction applies,
    /// multiples of hf (60; §11.2.6 αf = 1.5 − lw/(120hf) ≥ 0.5).
    pub max_len_hf: f64,
    /// Min effective weld length, multiples of hf (8) …
    pub min_len_hf: f64,
    /// … and absolute minimum (mm, 40).
    pub min_len_mm: f64,
    /// Bolt effective-area ratio Ae/A for tension (threaded part).
    pub bolt_ae_ratio: f64,
    /// Friction coefficient μ (surface treatment dependent).
    pub mu: f64,
    /// Slip-resistance factor 0.9 in Nvb = 0.9·nf·μ·P.
    pub slip_factor: f64,
    /// Friction-bolt tension capacity factor 0.8·P.
    pub friction_tension_factor: f64,
    /// Pretension override P (kN); 0 = table by grade/diameter.
    pub pretension_override_kn: f64,
    /// Hole-type factor k in Nvb = 0.9·k·nf·μ·P (1.0 standard hole,
    /// 0.85 oversized, 0.7/0.6 slotted).
    pub hole_factor: f64,
}

impl Default for GbConnCoefficients {
    fn default() -> Self {
        Self {
            beta_f: 1.22,
            throat_factor: 0.7,
            crater_hf: 1.0,
            max_len_hf: 60.0,
            min_len_hf: 8.0,
            min_len_mm: 40.0,
            bolt_ae_ratio: 0.78,
            mu: 0.45,
            slip_factor: 0.9,
            friction_tension_factor: 0.8,
            pretension_override_kn: 0.0,
            hole_factor: 1.0,
        }
    }
}

impl GbConnCoefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = GbConnCoefficients::default();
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
                "beta_f",
                "正面角焊缝强度增大系数 βf",
                "",
                d.beta_f,
                VerifiedSecondary,
                "GB 50017-2017 §11.2 (1.22 static, 1.0 dynamic)",
            ),
            p(
                "throat_factor",
                "焊缝计算厚度系数 he=0.7hf",
                "",
                d.throat_factor,
                VerifiedSecondary,
                "GB 50017-2017 §11.2",
            ),
            p(
                "crater_hf",
                "每端弧坑扣除（×hf）",
                "",
                d.crater_hf,
                VerifiedSecondary,
                "GB 50017-2017 §11.2 effective length lw = l − 2hf",
            ),
            p(
                "max_len_hf",
                "侧面角焊缝 αf 折减起始长度（×hf）",
                "",
                d.max_len_hf,
                VerifiedSecondary,
                "GB 50017-2017 §11.2.6 αf = 1.5 − lw/(120hf) ≥ 0.5 for lw > 60hf",
            ),
            p(
                "min_len_hf",
                "角焊缝最小计算长度（×hf）",
                "",
                d.min_len_hf,
                VerifiedSecondary,
                "GB 50017-2017 §11.2 (8hf)",
            ),
            p(
                "min_len_mm",
                "角焊缝最小计算长度",
                "mm",
                d.min_len_mm,
                VerifiedSecondary,
                "GB 50017-2017 §11.2 (40 mm)",
            ),
            p(
                "bolt_ae_ratio",
                "螺栓有效面积比 Ae/A",
                "",
                d.bolt_ae_ratio,
                Partial,
                "GB 50017-2017 §11.4 threaded effective area (diameter dependent; user value)",
            ),
            p(
                "mu",
                "摩擦面抗滑移系数 μ",
                "",
                d.mu,
                Partial,
                "GB 50017-2017 Table 11.4.2 by surface treatment / steel grade (0.45 blast-cleaned Q235 default)",
            ),
            p(
                "slip_factor",
                "抗滑移承载力系数 0.9",
                "",
                d.slip_factor,
                VerifiedSecondary,
                "GB 50017-2017 §11.4 Nvb = 0.9·nf·μ·P",
            ),
            p(
                "friction_tension_factor",
                "摩擦型螺栓受拉系数 0.8P",
                "",
                d.friction_tension_factor,
                VerifiedSecondary,
                "GB 50017-2017 §11.4 Ntb = 0.8P",
            ),
            p(
                "pretension_override_kn",
                "预拉力 P 覆盖值（0=查表）",
                "kN",
                d.pretension_override_kn,
                VerifiedSecondary,
                "GB 50017-2017 Table 11.4.2-2 pretension by grade/diameter",
            ),
            p(
                "hole_factor",
                "孔型系数 k",
                "",
                d.hole_factor,
                VerifiedSecondary,
                "GB 50017-2017 §11.4.2 (1.0 standard, 0.85 oversized, 0.7/0.6 slotted)",
            ),
        ]
    }
}

/// Effective fillet-weld length: deduct end craters; report
/// below-minimum through the returned flag.  Long side welds are
/// handled by the αf capacity reduction in the check (§11.2.6).
pub fn gb_effective_weld_len(len: f64, hf: f64, ends: f64, c: &GbConnCoefficients) -> (f64, bool) {
    if len <= 0.0 {
        return (0.0, false);
    }
    let lw = (len - ends * c.crater_hf * hf).max(0.0);
    let below_min = lw < (c.min_len_hf * hf).max(c.min_len_mm);
    (lw, below_min)
}

/// GB 50017 connection check.  `steel` = connected steel row,
/// `bolt_grade` = ordinary grade name or HS grade ("8.8"/"10.9").
/// Moment is carried as a stress couple on the weld throat / bolt
/// group summary: for welds σM = M/Ww with Ww from the side-weld
/// length as a vertical weld group of height `weld_len_side`
/// (partial — layout summary); for bolts the moment is converted to
/// an equivalent tension Nt,M = M/(0.8·lever) only when the user
/// sets `bearing_t`… — not done: bolt moment is reported as a
/// warning and ignored (partial, stated in report).
pub fn gb_check_connection(
    layout: &ConnLayout,
    f: &ConnForces,
    steel: &GbConnSteel,
    bolt_grade: &str,
    c: &GbConnCoefficients,
) -> (Vec<MemberCheck>, Vec<&'static str>) {
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    match layout.kind {
        ConnKind::FilletWeld => {
            let hf = layout.weld_size;
            let he = c.throat_factor * hf;
            let (lw_side, min_side) = gb_effective_weld_len(layout.weld_len_side, hf, 2.0, c);
            let (lw_front, min_front) = gb_effective_weld_len(layout.weld_len_front, hf, 2.0, c);
            if min_side || min_front {
                warnings
                    .push("fillet weld effective length below the GB 50017 minimum (8hf / 40 mm)");
            }
            // Axial force shared by side+front welds by area; frontal
            // weld strength increased by βf.  Shear on side welds.
            let a_side = he * lw_side;
            let a_front = he * lw_front;
            let a_tot = a_side + a_front;
            if a_tot <= 0.0 {
                warnings.push("fillet weld length is zero — connection not checked");
                return (checks, warnings);
            }
            let sigma_f = if a_front > 0.0 {
                f.n.abs() * (a_front / a_tot) / a_front
            } else {
                0.0
            };
            let sigma_side = if a_side > 0.0 {
                f.n.abs() * (a_side / a_tot) / a_side
            } else {
                0.0
            };
            let tau = if a_side > 0.0 {
                f.v.abs() / a_side
            } else {
                f.v.abs() / a_tot
            };
            // Moment stress on the side-weld group (two vertical welds
            // of height lw_side/2 each side summarised as one group:
            // Ww = he·lw_side²/6 with lw_side the total length).
            let sigma_m = if lw_side > 0.0 {
                f.m.abs() * 6.0 / (he * lw_side * lw_side)
            } else {
                0.0
            };
            let sigma = sigma_side + sigma_m;
            // §11.2.6 long side-weld reduction αf.
            let alpha_f = if lw_side > c.max_len_hf * hf {
                (1.5 - lw_side / (120.0 * hf)).max(0.5)
            } else {
                1.0
            };
            let value = ((sigma / c.beta_f).powi(2) + tau.powi(2)).sqrt() / alpha_f;
            let _ = sigma_f;
            checks.push(check(
                "gb.conn.fillet",
                "Fillet weld strength",
                "§11.2.2",
                value,
                steel.ffw,
                vec![
                    ("σf", sigma),
                    ("τf", tau),
                    ("βf", c.beta_f),
                    ("ffw", steel.ffw),
                    ("lw,side", lw_side),
                    ("αf", alpha_f),
                    ("lw,front", lw_front),
                ],
            ));
            if f.m.abs() > 0.0 {
                warnings.push("weld moment uses a summarised weld-group modulus (partial)");
            }
        }
        ConnKind::ButtWeld => {
            let lw = (layout.butt_len - 2.0 * layout.butt_t).max(0.0);
            let area = layout.butt_t * lw;
            if area <= 0.0 {
                warnings.push("butt weld area is zero — connection not checked");
                return (checks, warnings);
            }
            let sigma = f.n.abs() / area + f.m.abs() * 6.0 / (layout.butt_t * lw * lw);
            let cap = if f.n >= 0.0 { steel.ftw } else { steel.fcw };
            let tau = 1.5 * f.v.abs() / area;
            let value = (sigma.powi(2) + 3.0 * tau.powi(2)).sqrt();
            checks.push(check(
                "gb.conn.butt",
                "Butt weld strength (von Mises)",
                "§11.2.1",
                value,
                1.1 * cap,
                vec![("σ", sigma), ("τ", tau), ("ftw/fcw", cap), ("lw", lw)],
            ));
            checks.push(check(
                "gb.conn.butt_shear",
                "Butt weld shear",
                "§11.2.1",
                tau,
                steel.fvw,
                vec![("τ", tau), ("fvw", steel.fvw)],
            ));
        }
        ConnKind::OrdinaryBolts => {
            let Some(bg) = gb_bolt_grade(bolt_grade) else {
                warnings.push("unknown ordinary bolt grade — connection not checked");
                return (checks, warnings);
            };
            let d = layout.bolt_d;
            let a_bolt = std::f64::consts::PI * d * d / 4.0;
            let n_b = layout.bolt_count.max(1) as f64;
            let nv_cap = layout.shear_planes * a_bolt * bg.fvb;
            let nc_cap = d * layout.bearing_t * steel.fcb;
            let nt_cap = c.bolt_ae_ratio * a_bolt * bg.ftb;
            let nv = f.v.abs() / n_b;
            let nt = if f.n > 0.0 { f.n / n_b } else { 0.0 };
            checks.push(check(
                "gb.conn.bolt_shear",
                "Bolt shear",
                "§11.4.1",
                nv,
                nv_cap,
                vec![("Nv", nv), ("Nvb", nv_cap)],
            ));
            checks.push(check(
                "gb.conn.bolt_bearing",
                "Bolt bearing",
                "§11.4.1",
                nv,
                nc_cap,
                vec![("Nv", nv), ("Ncb", nc_cap), ("fcb", steel.fcb)],
            ));
            if nt > 0.0 {
                checks.push(check(
                    "gb.conn.bolt_tension",
                    "Bolt tension",
                    "§11.4.1",
                    nt,
                    nt_cap,
                    vec![("Nt", nt), ("Ntb", nt_cap)],
                ));
                let value = ((nv / nv_cap.min(nc_cap)).powi(2) + (nt / nt_cap).powi(2)).sqrt();
                checks.push(MemberCheck::interaction(
                    "gb.conn.bolt_combined",
                    "Bolt shear + tension",
                    "§11.4.1",
                    0,
                    value,
                    vec![
                        ("Nv/min(Nvb,Ncb)", nv / nv_cap.min(nc_cap)),
                        ("Nt/Ntb", nt / nt_cap),
                    ],
                ));
            }
            if f.m.abs() > 0.0 {
                warnings.push("bolt-group moment not modelled (partial) — axial/shear only");
            }
        }
        ConnKind::FrictionBolts => {
            let p_kn = if c.pretension_override_kn > 0.0 {
                c.pretension_override_kn
            } else {
                match gb_pretension_kn(bolt_grade, layout.bolt_d) {
                    Some(p) => p,
                    None => {
                        warnings.push(
                            "pretension not tabulated for this grade/diameter — set the P override",
                        );
                        return (checks, warnings);
                    }
                }
            };
            let p = p_kn * 1e3;
            let n_b = layout.bolt_count.max(1) as f64;
            let nv_cap = c.slip_factor * c.hole_factor * layout.friction_surfaces * c.mu * p;
            let nt_cap = c.friction_tension_factor * p;
            let nv = f.v.abs() / n_b;
            let nt = if f.n > 0.0 { f.n / n_b } else { 0.0 };
            checks.push(check(
                "gb.conn.friction_slip",
                "Friction bolt slip resistance",
                "§11.4.1",
                nv,
                nv_cap,
                vec![("Nv", nv), ("Nvb", nv_cap), ("P (kN)", p_kn), ("μ", c.mu)],
            ));
            if nt > 0.0 {
                checks.push(check(
                    "gb.conn.friction_tension",
                    "Friction bolt tension",
                    "§11.4.2",
                    nt,
                    nt_cap,
                    vec![("Nt", nt), ("Ntb", nt_cap)],
                ));
                let value = nv / nv_cap + nt / nt_cap;
                checks.push(MemberCheck::interaction(
                    "gb.conn.friction_combined",
                    "Friction bolt shear + tension",
                    "§11.4.2",
                    0,
                    value,
                    vec![("Nv/Nvb", nv / nv_cap), ("Nt/Ntb", nt / nt_cap)],
                ));
            }
            if f.m.abs() > 0.0 {
                warnings.push("bolt-group moment not modelled (partial) — axial/shear only");
            }
        }
    }
    (checks, warnings)
}

// ── ANSI/AISC 360 Chapter J (basics) ─────────────────────────────────────

/// AISC bolt group row (Table J3.2): nominal shear strength Fnv
/// (threads included / excluded) and tension Fnt, MPa.
#[derive(Debug, Clone, Copy)]
pub struct AiscBoltGroup {
    pub name: &'static str,
    pub fnv_incl: f64,
    pub fnv_excl: f64,
    pub fnt: f64,
    pub status: VerificationStatus,
}

pub const AISC_BOLT_GROUPS: &[AiscBoltGroup] = &[
    AiscBoltGroup {
        name: "Group 120 (A325)",
        fnv_incl: 370.0, // 54 ksi (360-22 metric)
        fnv_excl: 470.0, // 68 ksi
        fnt: 620.0,      // 90 ksi
        status: VerificationStatus::VerifiedSecondary,
    },
    AiscBoltGroup {
        name: "Group 150 (A490)",
        fnv_incl: 470.0, // 68 ksi
        fnv_excl: 580.0, // 84 ksi
        fnt: 780.0,      // 113 ksi
        status: VerificationStatus::VerifiedSecondary,
    },
];

pub fn aisc_bolt_group(name: &str) -> Option<&'static AiscBoltGroup> {
    AISC_BOLT_GROUPS.iter().find(|g| g.name == name)
}

/// AISC connection editable coefficients.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AiscConnCoefficients {
    /// Weld metal strength FEXX (MPa; E70 = 482).
    pub fexx: f64,
    /// φ welds / bolts (J2/J3: 0.75 LRFD).
    pub phi: f64,
    /// Ω welds / bolts (2.00 ASD).
    pub omega: f64,
    /// Fillet weld nominal stress factor 0.6·FEXX (J2.4).
    pub weld_factor: f64,
    /// Throat factor 0.707·w.
    pub throat_factor: f64,
    /// Bearing coefficient 1.2·lc·t·Fu (J3.10, deformation considered).
    pub bearing_lc_factor: f64,
    /// Bearing cap 2.4·d·t·Fu (J3.10).
    pub bearing_cap_factor: f64,
    /// Connected-material Fu for bearing (MPa; 0 = use steel fu input).
    pub fu_override: f64,
}

impl Default for AiscConnCoefficients {
    fn default() -> Self {
        Self {
            fexx: 482.0,
            phi: 0.75,
            omega: 2.0,
            weld_factor: 0.6,
            throat_factor: 0.707,
            bearing_lc_factor: 1.2,
            bearing_cap_factor: 2.4,
            fu_override: 0.0,
        }
    }
}

impl AiscConnCoefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = AiscConnCoefficients::default();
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
                "fexx",
                "焊条金属强度 FEXX (E70)",
                "MPa",
                d.fexx,
                VerifiedSecondary,
                "AISC 360 Table J2.5 (E70 = 70 ksi)",
            ),
            p(
                "phi",
                "φ 焊缝/螺栓 (LRFD)",
                "",
                d.phi,
                VerifiedSecondary,
                "AISC 360 §J2.4/§J3.6 (0.75)",
            ),
            p(
                "omega",
                "Ω 焊缝/螺栓 (ASD)",
                "",
                d.omega,
                VerifiedSecondary,
                "AISC 360 §J2.4/§J3.6 (2.00)",
            ),
            p(
                "weld_factor",
                "角焊缝名义强度系数 0.6FEXX",
                "",
                d.weld_factor,
                VerifiedSecondary,
                "AISC 360 Eq. J2-3 (directional increase not modelled)",
            ),
            p(
                "throat_factor",
                "焊喉系数 0.707w",
                "",
                d.throat_factor,
                VerifiedSecondary,
                "AISC 360 §J2.2a effective throat",
            ),
            p(
                "bearing_lc_factor",
                "承压系数 1.2lc·t·Fu",
                "",
                d.bearing_lc_factor,
                VerifiedSecondary,
                "AISC 360 Eq. J3-6a (deformation at hole considered)",
            ),
            p(
                "bearing_cap_factor",
                "承压上限 2.4d·t·Fu",
                "",
                d.bearing_cap_factor,
                VerifiedSecondary,
                "AISC 360 Eq. J3-6a cap",
            ),
            p(
                "fu_override",
                "承压材料 Fu 覆盖值（0=钢材 fu）",
                "MPa",
                d.fu_override,
                Partial,
                "AISC 360 §J3.10 connected-material Fu (user value)",
            ),
        ]
    }
}

/// AISC Chapter J basics.  `method_lrfd` selects φ vs Ω; `fu` =
/// connected steel ultimate strength (MPa); `threads_excluded`
/// selects the Table J3.2 column.  Friction (slip-critical) bolts
/// map to the bolt shear/tension checks with a warning (slip
/// resistance J3.8 not modelled — partial).
pub fn aisc_check_connection(
    layout: &ConnLayout,
    f: &ConnForces,
    bolt_group: &str,
    threads_excluded: bool,
    fu: f64,
    method_lrfd: bool,
    c: &AiscConnCoefficients,
) -> (Vec<MemberCheck>, Vec<&'static str>) {
    let mut checks = Vec::new();
    let mut warnings: Vec<&'static str> = Vec::new();
    let factor = if method_lrfd { c.phi } else { 1.0 / c.omega };
    match layout.kind {
        ConnKind::FilletWeld => {
            let throat = c.throat_factor * layout.weld_size;
            let len = layout.weld_len_side + layout.weld_len_front;
            if throat <= 0.0 || len <= 0.0 {
                warnings.push("fillet weld size/length is zero — connection not checked");
                return (checks, warnings);
            }
            let rn = c.weld_factor * c.fexx * throat * len;
            let demand = (f.n.powi(2) + f.v.powi(2)).sqrt();
            checks.push(check(
                "aisc.conn.fillet",
                "Fillet weld strength",
                "§J2.4",
                demand,
                factor * rn,
                vec![("Rn", rn), ("φ/Ω factor", factor), ("FEXX", c.fexx)],
            ));
            if f.m.abs() > 0.0 {
                warnings.push("weld-group moment not modelled in AISC basics (partial)");
            }
        }
        ConnKind::ButtWeld => {
            // Complete-joint-penetration groove weld: base-metal
            // strength governs (J2.5); checked as tension/shear on
            // the weld area with Fu-based nominal strength (partial).
            let area = layout.butt_t * layout.butt_len;
            if area <= 0.0 {
                warnings.push("butt weld area is zero — connection not checked");
                return (checks, warnings);
            }
            let rn = fu * area;
            checks.push(check(
                "aisc.conn.cjp",
                "CJP groove weld (base metal)",
                "§J2.5",
                f.n.abs(),
                factor * rn,
                vec![("Rn", rn), ("Fu", fu)],
            ));
            warnings.push("CJP weld checked on base-metal Fu only (partial)");
        }
        ConnKind::OrdinaryBolts | ConnKind::FrictionBolts => {
            let Some(bg) = aisc_bolt_group(bolt_group) else {
                warnings.push("unknown AISC bolt group — connection not checked");
                return (checks, warnings);
            };
            if layout.kind == ConnKind::FrictionBolts {
                warnings.push("slip-critical resistance (J3.8) not modelled — bearing-type checks shown (partial)");
            }
            let d = layout.bolt_d;
            let a_bolt = std::f64::consts::PI * d * d / 4.0;
            let n_b = layout.bolt_count.max(1) as f64;
            let fnv = if threads_excluded {
                bg.fnv_excl
            } else {
                bg.fnv_incl
            };
            let rn_shear = fnv * a_bolt * layout.shear_planes;
            let rn_tension = bg.fnt * a_bolt;
            let fu_b = if c.fu_override > 0.0 {
                c.fu_override
            } else {
                fu
            };
            let rn_bearing = if layout.clear_dist > 0.0 {
                (c.bearing_lc_factor * layout.clear_dist * layout.bearing_t * fu_b)
                    .min(c.bearing_cap_factor * d * layout.bearing_t * fu_b)
            } else {
                c.bearing_cap_factor * d * layout.bearing_t * fu_b
            };
            let nv = f.v.abs() / n_b;
            let nt = if f.n > 0.0 { f.n / n_b } else { 0.0 };
            checks.push(check(
                "aisc.conn.bolt_shear",
                "Bolt shear",
                "§J3.6",
                nv,
                factor * rn_shear,
                vec![("Rn", rn_shear), ("Fnv", fnv)],
            ));
            checks.push(check(
                "aisc.conn.bolt_bearing",
                "Bolt bearing / tearout",
                "§J3.10",
                nv,
                factor * rn_bearing,
                vec![("Rn", rn_bearing), ("Fu", fu_b)],
            ));
            if nt > 0.0 {
                checks.push(check(
                    "aisc.conn.bolt_tension",
                    "Bolt tension",
                    "§J3.6",
                    nt,
                    factor * rn_tension,
                    vec![("Rn", rn_tension), ("Fnt", bg.fnt)],
                ));
                // Combined tension+shear J3.7: F'nt = 1.3Fnt − (Fnt/(φFnv))·frv ≤ Fnt
                let frv = nv / (layout.shear_planes * a_bolt);
                let fnt_mod = (1.3 * bg.fnt - (bg.fnt / (factor * fnv)) * frv).min(bg.fnt);
                checks.push(check(
                    "aisc.conn.bolt_combined",
                    "Bolt tension + shear (modified Fnt)",
                    "§J3.7",
                    nt,
                    factor * fnt_mod.max(0.0) * a_bolt,
                    vec![("F'nt", fnt_mod), ("frv", frv)],
                ));
            }
            if f.m.abs() > 0.0 {
                warnings.push("bolt-group moment not modelled (partial) — axial/shear only");
            }
        }
    }
    (checks, warnings)
}

#[cfg(test)]
#[path = "connections_tests.rs"]
mod tests;
