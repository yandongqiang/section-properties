//! Plate / shell / wall RC design (building-design round 4, phase 1,
//! 2026-12): Wood–Armer design moments from shell Mx/My/Mxy, required
//! reinforcement per metre (top/bottom, x/y), crack-width estimate,
//! punching shear at columns (GB 50010 §6.5 style), and a simplified
//! wall axial–flexure equivalent-column-strip check.
//!
//! **Units:** mm, N, MPa; moments per unit width in N·mm/mm
//! (numerically equal to N·m/m), membrane forces in N/mm
//! (= kN/m), reinforcement in mm²/m.  Moment sign: **sagging
//! positive** (bottom face in tension) — the model layer converts
//! from the shell resultants, whose Mx is top-face-tension positive.
//! Axial force `n` is tension positive where used.
//!
//! **Verification status:** Wood–Armer is a published yield-line
//! design method (not a code transcription); every numeric
//! coefficient is `Partial` (secondary sources / memory), GUI-editable
//! with its default shown.  Punching follows the GB 50010 §6.5 form
//! from secondary sources.  Not modelled: membrane–bending
//! interaction beyond the additive tensile-membrane term, in-plane
//! wall moment integration over the wall length, punching moment
//! transfer beyond the editable amplification factor, shear
//! reinforcement detailing, deflection of plates.

use crate::gb50010;
use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_PARTIAL: &str = "GB 50010 / Wood–Armer style value from secondary sources / memory — re-check against the printed standard";

// ── Coefficients (all GUI-editable, all partial) ─────────────────────────

/// Editable plate-RC coefficients with provenance (all partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// γ0 importance factor.
    pub gamma0: f64,
    /// Minimum reinforcement ratio (each direction, each face total
    /// basis: As,min = ρ·1000·h).
    pub rho_min: f64,
    /// Minimum ratio k·ft/fy (the larger of the two governs).
    pub rho_min_k: f64,
    /// Maximum reinforcement ratio (ξ cap is separate).
    pub rho_max: f64,
    /// Tensile membrane force → added As factor k·N/fy.
    pub membrane_k: f64,
    /// Crack-width αcr (flexure pattern).
    pub crack_alpha: f64,
    /// Crack formula cover term k·cs.
    pub crack_cs_k: f64,
    /// Crack formula diameter term k·deq/ρte.
    pub crack_deq_k: f64,
    /// Crack σs lever-arm factor: σs = M/(k·h0·As).
    pub crack_lever_k: f64,
    /// Crack width limit wlim (mm).
    pub w_lim: f64,
    /// Punching capacity k·βh·ft·η·um·h0.
    pub punching_k: f64,
    /// Punching η1 = a + b/βs: a.
    pub punching_eta1_a: f64,
    /// Punching η1 coefficient b.
    pub punching_eta1_b: f64,
    /// Punching η2 = a + αs·h0/(b·um): a.
    pub punching_eta2_a: f64,
    /// Punching η2 denominator factor b.
    pub punching_eta2_b: f64,
    /// Punching αs, interior column.
    pub punching_alpha_interior: f64,
    /// Punching αs, edge column.
    pub punching_alpha_edge: f64,
    /// Punching αs, corner column.
    pub punching_alpha_corner: f64,
    /// Punching βh at h ≤ 800 mm.
    pub punching_beta_h_800: f64,
    /// Punching βh at h ≥ 2000 mm.
    pub punching_beta_h_2000: f64,
    /// Punching stirrup contribution k·fyv·Asv.
    pub punching_stirrup_k: f64,
    /// Punching section limit with stirrups k·βh·ft·η·um·h0.
    pub punching_section_k: f64,
    /// Unbalanced-moment amplification: Fl,eq = Fl·(1 + k·|M|/(Fl·h0));
    /// 0 = moment transfer not modelled (default).
    pub punching_moment_k: f64,
    /// Wall-strip stability: φ from GB 50010 Table 6.2.15 pattern is
    /// reused; this factor scales the axial capacity (0.9 pattern).
    pub wall_axial_factor: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            gamma0: 1.0,
            rho_min: 0.002,
            rho_min_k: 0.45,
            rho_max: 0.04,
            membrane_k: 1.0,
            crack_alpha: 1.9,
            crack_cs_k: 1.9,
            crack_deq_k: 0.08,
            crack_lever_k: 0.87,
            w_lim: 0.3,
            punching_k: 0.7,
            punching_eta1_a: 0.4,
            punching_eta1_b: 1.2,
            punching_eta2_a: 0.5,
            punching_eta2_b: 4.0,
            punching_alpha_interior: 40.0,
            punching_alpha_edge: 30.0,
            punching_alpha_corner: 20.0,
            punching_beta_h_800: 1.0,
            punching_beta_h_2000: 0.9,
            punching_stirrup_k: 0.8,
            punching_section_k: 1.05,
            punching_moment_k: 0.0,
            wall_axial_factor: 0.9,
        }
    }
}

impl Coefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Coefficients::default();
        let p = |key, label, unit, default| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source: SRC_PARTIAL,
        };
        vec![
            p("gamma0", "γ0 结构重要性系数", "", d.gamma0),
            p("rho_min", "板最小配筋率", "", d.rho_min),
            p("rho_min_k", "板最小配筋率 k·ft/fy", "", d.rho_min_k),
            p("rho_max", "板最大配筋率", "", d.rho_max),
            p("membrane_k", "膜拉力附加配筋系数 k·N/fy", "", d.membrane_k),
            p("crack_alpha", "裂缝 αcr", "", d.crack_alpha),
            p("crack_cs_k", "裂缝保护层项 k·cs", "", d.crack_cs_k),
            p("crack_deq_k", "裂缝直径项 k·deq/ρte", "", d.crack_deq_k),
            p(
                "crack_lever_k",
                "裂缝 σs 力臂系数 k·h0",
                "",
                d.crack_lever_k,
            ),
            p("w_lim", "裂缝宽度限值 wlim", "mm", d.w_lim),
            p("punching_k", "冲切承载力 k·βh·ft·η·um·h0", "", d.punching_k),
            p(
                "punching_eta1_a",
                "冲切 η1 = a+b/βs 之 a",
                "",
                d.punching_eta1_a,
            ),
            p("punching_eta1_b", "冲切 η1 系数 b", "", d.punching_eta1_b),
            p(
                "punching_eta2_a",
                "冲切 η2 = a+αs·h0/(b·um) 之 a",
                "",
                d.punching_eta2_a,
            ),
            p(
                "punching_eta2_b",
                "冲切 η2 分母系数 b",
                "",
                d.punching_eta2_b,
            ),
            p(
                "punching_alpha_interior",
                "冲切 αs（中柱）",
                "",
                d.punching_alpha_interior,
            ),
            p(
                "punching_alpha_edge",
                "冲切 αs（边柱）",
                "",
                d.punching_alpha_edge,
            ),
            p(
                "punching_alpha_corner",
                "冲切 αs（角柱）",
                "",
                d.punching_alpha_corner,
            ),
            p(
                "punching_beta_h_800",
                "冲切 βh（h≤800）",
                "",
                d.punching_beta_h_800,
            ),
            p(
                "punching_beta_h_2000",
                "冲切 βh（h≥2000）",
                "",
                d.punching_beta_h_2000,
            ),
            p(
                "punching_stirrup_k",
                "冲切箍筋项 k·fyv·Asv",
                "",
                d.punching_stirrup_k,
            ),
            p(
                "punching_section_k",
                "冲切截面限制 k·βh·ft·η·um·h0",
                "",
                d.punching_section_k,
            ),
            p(
                "punching_moment_k",
                "冲切不平衡弯矩放大系数（0=不计）",
                "",
                d.punching_moment_k,
            ),
            p(
                "wall_axial_factor",
                "墙条带轴压系数",
                "",
                d.wall_axial_factor,
            ),
        ]
    }
}

// ── Materials / section ──────────────────────────────────────────────────

/// Material design values (MPa).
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

impl Materials {
    fn gb_materials(&self) -> gb50010::Materials {
        gb50010::Materials {
            fcu_k: self.fcu_k,
            fc: self.fc,
            ft: self.ft,
            ftk: self.ftk,
            ec: self.ec,
            fy: self.fy,
            fy_c: self.fy_c,
            fyv: self.fyv,
            es: self.es,
            plain_bar: self.plain_bar,
        }
    }
}

/// Plate design parameters (mm; As in mm²/m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateParams {
    /// Plate thickness h.
    pub thickness: f64,
    /// Cover to bar centroid, bottom / top faces (a_s).
    pub a_s_bot: f64,
    pub a_s_top: f64,
    /// Cover to bar surface cs (crack width), bottom / top.
    pub cover_bot: f64,
    pub cover_top: f64,
    /// Bar diameter (mm) for crack width deq.
    pub bar_dia: f64,
    /// Provided reinforcement (mm²/m): x/y × bottom/top.
    pub asx_bot: f64,
    pub asy_bot: f64,
    pub asx_top: f64,
    pub asy_top: f64,
}

/// Shell design forces at one point (sagging-positive moments
/// N·mm/mm, membrane N/mm tension +).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ShellForces {
    pub mx: f64,
    pub my: f64,
    pub mxy: f64,
    pub nx: f64,
    pub ny: f64,
    pub nxy: f64,
    pub qx: f64,
    pub qy: f64,
}

// ── Wood–Armer ───────────────────────────────────────────────────────────

/// Wood–Armer design moments (magnitudes, N·mm/mm).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DesignMoments {
    pub bot_x: f64,
    pub bot_y: f64,
    pub top_x: f64,
    pub top_y: f64,
}

/// One face of the Wood–Armer rules: sagging design moments from
/// (mx, my, mxy), all magnitudes ≥ 0.
fn wood_armer_face(mx: f64, my: f64, mxy: f64) -> (f64, f64) {
    let a = mxy.abs();
    let mut dx = mx + a;
    let mut dy = my + a;
    if dx < 0.0 {
        dx = 0.0;
        dy = my + if mx != 0.0 { mxy * mxy / mx.abs() } else { 0.0 };
    }
    if dy < 0.0 {
        dy = 0.0;
        dx = mx + if my != 0.0 { mxy * mxy / my.abs() } else { 0.0 };
    }
    (dx.max(0.0), dy.max(0.0))
}

/// Wood–Armer design moments for both faces.  The top (hogging) face
/// is the same rule applied to (−mx, −my, mxy).
pub fn wood_armer(mx: f64, my: f64, mxy: f64) -> DesignMoments {
    let (bot_x, bot_y) = wood_armer_face(mx, my, mxy);
    let (top_x, top_y) = wood_armer_face(-mx, -my, mxy);
    DesignMoments {
        bot_x,
        bot_y,
        top_x,
        top_y,
    }
}

// ── Required reinforcement per metre ─────────────────────────────────────

/// Required As (mm²/m) for design moment `m` (N·mm/mm, magnitude)
/// on a 1 m strip, singly reinforced.  Returns (As, ξ, insufficient)
/// where insufficient means ξ would exceed ξb (compression steel or
/// a thicker plate is needed); As is then the ξb value.
pub fn required_as(
    m: f64,
    thickness: f64,
    a_s: f64,
    mat: &Materials,
    coef: &Coefficients,
) -> (f64, f64, bool) {
    let b = 1000.0;
    let h0 = (thickness - a_s).max(1.0);
    let a1fc = gb50010::alpha1(mat.fcu_k) * mat.fc;
    let gb_coef = gb50010::Coefficients::default();
    let xb = gb50010::xi_b(mat.fcu_k, mat.fy, mat.es, &gb_coef);
    // Moment per mm width → per metre strip: M = m · 1000 (N·mm).
    let alpha_s = (m.abs() * b) / (a1fc * b * h0 * h0);
    let disc = 1.0 - 2.0 * alpha_s;
    let (xi, insufficient) = if disc < 0.0 {
        (1.0, true)
    } else {
        let xi = 1.0 - disc.sqrt();
        if xi > xb { (xb, true) } else { (xi, false) }
    };
    let as_req = a1fc * b * xi * h0 / mat.fy;
    let as_min = coef.rho_min.max(coef.rho_min_k * mat.ft / mat.fy) * b * thickness;
    (as_req.max(as_min), xi, insufficient)
}

/// Moment capacity (N·mm/mm) of a 1 m strip with provided As
/// (mm²/m), singly reinforced.
pub fn moment_capacity_per_m(as_prov: f64, thickness: f64, a_s: f64, mat: &Materials) -> f64 {
    let b = 1000.0;
    let h0 = (thickness - a_s).max(1.0);
    let a1fc = gb50010::alpha1(mat.fcu_k) * mat.fc;
    let x = mat.fy * as_prov / (a1fc * b);
    let mu_strip = a1fc * b * x * (h0 - x / 2.0);
    mu_strip / b
}

/// Crack width estimate (mm) for quasi-permanent moment `mq`
/// (N·mm/mm magnitude) with provided As (mm²/m) on that face.
/// GB 50010 §7.1.2 form with editable coefficients (partial).
pub fn crack_width(
    mq: f64,
    as_prov: f64,
    par: &PlateParams,
    top: bool,
    mat: &Materials,
    coef: &Coefficients,
) -> f64 {
    if mq <= 0.0 || as_prov <= 0.0 {
        return 0.0;
    }
    let (a_s, cs) = if top {
        (par.a_s_top, par.cover_top)
    } else {
        (par.a_s_bot, par.cover_bot)
    };
    let h0 = (par.thickness - a_s).max(1.0);
    // σs = M/(k·h0·As) with M per metre strip.
    let sigma_s = mq * 1000.0 / (coef.crack_lever_k * h0 * as_prov);
    let ate = 0.5 * 1000.0 * par.thickness;
    let rho_te = (as_prov / ate).max(0.01);
    let psi = gb50010::psi_crack(mat.ftk, rho_te, sigma_s, &gb50010::Coefficients::default());
    let deq = if mat.plain_bar {
        par.bar_dia / 0.7
    } else {
        par.bar_dia
    };
    coef.crack_alpha * psi * sigma_s / mat.es
        * (coef.crack_cs_k * cs + coef.crack_deq_k * deq / rho_te)
}

// ── Plate point check ────────────────────────────────────────────────────

/// Check kinds for plate / wall / punching rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CheckKind {
    PlateFlexureXBot,
    PlateFlexureYBot,
    PlateFlexureXTop,
    PlateFlexureYTop,
    PlateCrack,
    PlateMinReinforcement,
    Punching,
    PunchingSection,
    WallAxialFlexure,
}

impl CheckKind {
    pub const ALL: [CheckKind; 9] = [
        CheckKind::PlateFlexureXBot,
        CheckKind::PlateFlexureYBot,
        CheckKind::PlateFlexureXTop,
        CheckKind::PlateFlexureYTop,
        CheckKind::PlateCrack,
        CheckKind::PlateMinReinforcement,
        CheckKind::Punching,
        CheckKind::PunchingSection,
        CheckKind::WallAxialFlexure,
    ];
    pub fn label(self) -> &'static str {
        match self {
            CheckKind::PlateFlexureXBot => "Plate flexure x bottom (Wood–Armer)",
            CheckKind::PlateFlexureYBot => "Plate flexure y bottom (Wood–Armer)",
            CheckKind::PlateFlexureXTop => "Plate flexure x top (Wood–Armer)",
            CheckKind::PlateFlexureYTop => "Plate flexure y top (Wood–Armer)",
            CheckKind::PlateCrack => "Plate crack width",
            CheckKind::PlateMinReinforcement => "Plate minimum reinforcement",
            CheckKind::Punching => "Punching shear",
            CheckKind::PunchingSection => "Punching section limit",
            CheckKind::WallAxialFlexure => "Wall strip axial–flexure",
        }
    }
    pub fn clause(self) -> &'static str {
        match self {
            CheckKind::Punching | CheckKind::PunchingSection => "GB 50010 §6.5 (partial)",
            CheckKind::PlateCrack => "GB 50010 §7.1.2 (partial)",
            CheckKind::WallAxialFlexure => "GB 50010 §6.2 strip (partial)",
            _ => "Wood–Armer / GB 50010 §6.2 (partial)",
        }
    }
    pub fn group(self) -> u8 {
        match self {
            CheckKind::PlateFlexureXBot
            | CheckKind::PlateFlexureYBot
            | CheckKind::PlateFlexureXTop
            | CheckKind::PlateFlexureYTop => 0,
            CheckKind::PlateCrack => 4,
            CheckKind::PlateMinReinforcement => 5,
            CheckKind::Punching | CheckKind::PunchingSection => 3,
            CheckKind::WallAxialFlexure => 1,
        }
    }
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

/// Required reinforcement (mm²/m) from one force set.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Required {
    pub asx_bot: f64,
    pub asy_bot: f64,
    pub asx_top: f64,
    pub asy_top: f64,
    pub insufficient: bool,
}

/// Result of checking one plate point.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateResult {
    pub checks: Vec<Check>,
    pub required: Required,
    pub design_moments: DesignMoments,
}

/// Check one plate point under ULS forces `f`; `mq` optionally gives
/// quasi-permanent forces for the crack-width check.
pub fn check_plate_point(
    par: &PlateParams,
    mat: &Materials,
    f: &ShellForces,
    mq: Option<&ShellForces>,
    coef: &Coefficients,
) -> PlateResult {
    let g0 = coef.gamma0;
    let dm = wood_armer(f.mx * g0, f.my * g0, f.mxy * g0);
    // Tensile membrane adds As on both faces (split evenly — partial):
    // As,add = k·(max(N,0) + |Nxy|)·1000/fy per metre, half per face.
    let add_x = coef.membrane_k * (f.nx.max(0.0) + f.nxy.abs()) * 1000.0 / mat.fy / 2.0;
    let add_y = coef.membrane_k * (f.ny.max(0.0) + f.nxy.abs()) * 1000.0 / mat.fy / 2.0;
    let (rxb, xib, ib) = required_as(dm.bot_x, par.thickness, par.a_s_bot, mat, coef);
    let (ryb, _, ib2) = required_as(dm.bot_y, par.thickness, par.a_s_bot, mat, coef);
    let (rxt, xit, it) = required_as(dm.top_x, par.thickness, par.a_s_top, mat, coef);
    let (ryt, _, it2) = required_as(dm.top_y, par.thickness, par.a_s_top, mat, coef);
    let required = Required {
        asx_bot: rxb + add_x,
        asy_bot: ryb + add_y,
        asx_top: rxt + add_x,
        asy_top: ryt + add_y,
        insufficient: ib || ib2 || it || it2,
    };
    let mut checks = Vec::new();
    let flex = |kind, m_d, as_req, as_prov, a_s, xi| {
        let cap_m = moment_capacity_per_m(as_prov, par.thickness, a_s, mat);
        Check {
            kind,
            ratio: if as_prov > 0.0 {
                as_req / as_prov
            } else {
                f64::INFINITY
            },
            demand: m_d,
            capacity: cap_m,
            detail: vec![
                ("m*(kN·m/m)", m_d / 1000.0),
                ("As,req(mm2/m)", as_req),
                ("As,prov(mm2/m)", as_prov),
                ("ξ", xi),
            ],
        }
    };
    checks.push(flex(
        CheckKind::PlateFlexureXBot,
        dm.bot_x,
        required.asx_bot,
        par.asx_bot,
        par.a_s_bot,
        xib,
    ));
    checks.push(flex(
        CheckKind::PlateFlexureYBot,
        dm.bot_y,
        required.asy_bot,
        par.asy_bot,
        par.a_s_bot,
        0.0,
    ));
    checks.push(flex(
        CheckKind::PlateFlexureXTop,
        dm.top_x,
        required.asx_top,
        par.asx_top,
        par.a_s_top,
        xit,
    ));
    checks.push(flex(
        CheckKind::PlateFlexureYTop,
        dm.top_y,
        required.asy_top,
        par.asy_top,
        par.a_s_top,
        0.0,
    ));
    // Minimum reinforcement (provided vs ρmin·1000·h, each face/dir).
    let as_min = coef.rho_min.max(coef.rho_min_k * mat.ft / mat.fy) * 1000.0 * par.thickness;
    let prov_min = par
        .asx_bot
        .min(par.asy_bot)
        .min(par.asx_top)
        .min(par.asy_top);
    checks.push(Check {
        kind: CheckKind::PlateMinReinforcement,
        ratio: as_min / prov_min.max(1e-9),
        demand: as_min,
        capacity: prov_min,
        detail: vec![("As,min(mm2/m)", as_min)],
    });
    if let Some(q) = mq {
        let dmq = wood_armer(q.mx, q.my, q.mxy);
        let w = crack_width(
            dmq.bot_x.max(dmq.bot_y),
            par.asx_bot.max(par.asy_bot),
            par,
            false,
            mat,
            coef,
        )
        .max(crack_width(
            dmq.top_x.max(dmq.top_y),
            par.asx_top.max(par.asy_top),
            par,
            true,
            mat,
            coef,
        ));
        checks.push(Check {
            kind: CheckKind::PlateCrack,
            ratio: w / coef.w_lim,
            demand: w,
            capacity: coef.w_lim,
            detail: vec![("w(mm)", w), ("wlim(mm)", coef.w_lim)],
        });
    }
    PlateResult {
        checks,
        required,
        design_moments: dm,
    }
}

// ── Punching shear ───────────────────────────────────────────────────────

/// Column position for punching.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColumnPosition {
    Interior,
    Edge,
    Corner,
}

/// Punching input (mm, N, N·mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PunchingInput {
    /// Column dimensions cx × cy.
    pub cx: f64,
    pub cy: f64,
    /// Slab thickness h and effective depth h0.
    pub thickness: f64,
    pub h0: f64,
    pub position: ColumnPosition,
    /// Punching force Fl (N, magnitude).
    pub fl: f64,
    /// Unbalanced moment (N·mm, magnitude); only used through
    /// `punching_moment_k`.
    pub moment: f64,
    /// Total stirrup area crossing the critical section (mm²).
    pub asv: f64,
}

/// Punching result.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PunchingResult {
    /// Critical perimeter um (mm).
    pub um: f64,
    pub eta: f64,
    pub beta_h: f64,
    /// Capacity without stirrups (N).
    pub capacity: f64,
    /// Capacity with stirrups, capped by the section limit (N).
    pub capacity_with_stirrups: f64,
    /// Section limit (N).
    pub section_limit: f64,
    /// Equivalent demand incl. moment amplification (N).
    pub demand: f64,
    pub ratio: f64,
}

/// Critical perimeter um (mm) at h0/2 from the column faces
/// (edge/corner forms partial).
pub fn critical_perimeter(cx: f64, cy: f64, h0: f64, pos: ColumnPosition) -> f64 {
    match pos {
        ColumnPosition::Interior => 2.0 * (cx + cy) + 4.0 * h0,
        // Flush on one side: three-sided critical section.
        ColumnPosition::Edge => cx + 2.0 * cy + 2.0 * h0,
        ColumnPosition::Corner => cx + cy + h0,
    }
}

/// Punching shear check (GB 50010 §6.5 form, partial).
pub fn punching(i: &PunchingInput, mat: &Materials, coef: &Coefficients) -> PunchingResult {
    let um = critical_perimeter(i.cx, i.cy, i.h0, i.position);
    let beta_s = (i.cx.max(i.cy) / i.cx.min(i.cy).max(1.0)).max(1.0);
    let alpha_s = match i.position {
        ColumnPosition::Interior => coef.punching_alpha_interior,
        ColumnPosition::Edge => coef.punching_alpha_edge,
        ColumnPosition::Corner => coef.punching_alpha_corner,
    };
    let eta1 = coef.punching_eta1_a + coef.punching_eta1_b / beta_s;
    let eta2 = coef.punching_eta2_a + alpha_s * i.h0 / (coef.punching_eta2_b * um.max(1.0));
    let eta = eta1.min(eta2);
    let beta_h = if i.thickness <= 800.0 {
        coef.punching_beta_h_800
    } else if i.thickness >= 2000.0 {
        coef.punching_beta_h_2000
    } else {
        let t = (i.thickness - 800.0) / 1200.0;
        coef.punching_beta_h_800 + t * (coef.punching_beta_h_2000 - coef.punching_beta_h_800)
    };
    let base = beta_h * mat.ft * eta * um * i.h0;
    let capacity = coef.punching_k * base;
    let section_limit = coef.punching_section_k * base;
    let capacity_with_stirrups =
        (capacity + coef.punching_stirrup_k * mat.fyv * i.asv).min(section_limit);
    let demand = coef.gamma0
        * i.fl.abs()
        * (1.0
            + if i.fl.abs() > 0.0 && i.h0 > 0.0 {
                coef.punching_moment_k * i.moment.abs() / (i.fl.abs() * i.h0)
            } else {
                0.0
            });
    let cap = if i.asv > 0.0 {
        capacity_with_stirrups
    } else {
        capacity
    };
    PunchingResult {
        um,
        eta,
        beta_h,
        capacity,
        capacity_with_stirrups,
        section_limit,
        demand,
        ratio: if cap > 0.0 {
            demand / cap
        } else {
            f64::INFINITY
        },
    }
}

// ── Wall equivalent column strip ─────────────────────────────────────────

/// Wall strip input: a vertical strip of width `strip_width` (mm)
/// and thickness `thickness` (mm) under axial force `n` (N, tension
/// +) and out-of-plane moment `m` (N·mm) for the whole strip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WallStripInput {
    pub strip_width: f64,
    pub thickness: f64,
    /// Effective length l0 (mm) for stability φ.
    pub l0: f64,
    /// Vertical reinforcement per face (mm², whole strip).
    pub as_face: f64,
    /// Rebar centroid to face (mm).
    pub a_s: f64,
    pub n: f64,
    pub m: f64,
    pub design_mode: bool,
}

/// Wall strip result.
#[derive(Debug, Clone, PartialEq)]
pub struct WallStripResult {
    pub ratio: f64,
    /// Required vertical As per face (mm², design mode).
    pub as_required_face: f64,
    pub phi: f64,
    pub detail: Vec<(&'static str, f64)>,
}

/// Simplified wall axial–flexure check: the strip is an RC column
/// (b = strip width, h = thickness) checked with the GB 50010
/// normal-section equilibrium; axial stability φ from l0/i with
/// i = t/√12.  Partial: in-plane wall moment is not integrated.
pub fn wall_strip(i: &WallStripInput, mat: &Materials, coef: &Coefficients) -> WallStripResult {
    let sec = gb50010::Section::rect(i.strip_width, i.thickness);
    let par = gb50010::MemberParams {
        as_bot: i.as_face,
        as_top: i.as_face,
        av_s: 0.0,
        ast1_s: 0.0,
        astl: 0.0,
        cover: i.a_s,
        a_s: i.a_s,
        a_s_top: i.a_s,
        bar_dia: 12.0,
        l0x: i.l0,
        l0y: i.l0,
        length: i.l0,
        concentrated_shear: false,
        design_mode: i.design_mode,
        symmetric: true,
    };
    let gb_coef = gb50010::Coefficients {
        gamma0: coef.gamma0,
        axial_comp_factor: coef.wall_axial_factor,
        ..Default::default()
    };
    let f = gb50010::Forces {
        n: i.n,
        m: i.m,
        v: 0.0,
        t: 0.0,
    };
    let res = gb50010::check_member(&sec, &mat.gb_materials(), &par, &f, None, None, &gb_coef);
    let ratio = res
        .checks
        .iter()
        .filter(|c| {
            matches!(
                c.kind,
                gb50010::CheckKind::Flexure
                    | gb50010::CheckKind::EccentricCompression
                    | gb50010::CheckKind::AxialCompression
                    | gb50010::CheckKind::AxialTension
                    | gb50010::CheckKind::EccentricTension
            )
        })
        .map(|c| c.ratio)
        .fold(0.0f64, f64::max);
    let i_rad = i.thickness / 12f64.sqrt();
    let phi = gb50010::phi_stability(i.l0 / i_rad.max(1.0));
    WallStripResult {
        ratio,
        as_required_face: res.required.as_bot.max(res.required.as_top),
        phi,
        detail: vec![
            ("N(kN)", i.n / 1e3),
            ("M(kN·m)", i.m / 1e6),
            ("φ", phi),
            ("l0/t", i.l0 / i.thickness.max(1.0)),
        ],
    }
}

#[cfg(test)]
#[path = "plate_rc_tests.rs"]
mod tests;
