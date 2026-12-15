//! SRC （型钢混凝土） member design, JGJ 138 style (building-design
//! round 4, phase 1, 2026-12).
//!
//! Encased I/H steel shape + longitudinal rebar + rectangular concrete
//! section.  Normal-section capacity is a strain-compatibility
//! (fibre/layer) N–M interaction: concrete rectangular stress block
//! (GB 50010 α1/β1, shape overlap subtracted), rebar and steel-shape
//! fibres elastic–perfectly plastic.  Shear is a superposition of
//! concrete + stirrup + steel-web terms.  Axial-compression ratio,
//! minimum steel / rebar / stirrup ratios, cover and slenderness are
//! detailing checks; second-order magnification reuses the GB 50010
//! Cm·ηns pattern.
//!
//! **Units:** mm, N, MPa, N·mm.  Axial force `N` is **tension
//! positive**; moment `M` sagging positive (compression on the top
//! face, `as_bot` at the bottom).
//!
//! **Verification status: every coefficient is `Partial`.**  JGJ 138
//! values here are from secondary sources / memory, not checked
//! against the printed standard; each one is GUI-editable with its
//! default shown (see [`Coefficients::provenance`]).  The fibre N–M
//! model itself is a general strain-compatibility method, not a
//! transcription of a JGJ 138 closed form (the code's superposition
//! formulas are not reproduced).  Not modelled: shape local buckling
//! inside concrete, bond / studs between shape and concrete, joint
//! core, biaxial bending of SRC, torsion, crack width / deflection.

use crate::gb50010;
use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_PARTIAL: &str =
    "JGJ 138 style value from secondary sources / memory — re-check against the printed standard";

// ── Coefficients (all GUI-editable, all partial) ─────────────────────────

/// Editable SRC code coefficients with provenance.  All defaults are
/// partial (secondary sources).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    /// γ0 importance factor.
    pub gamma0: f64,
    /// εcu base value (GB 50010 §6.2.1-5 form).
    pub eps_cu_base: f64,
    /// εcu reduction per MPa of fcu,k above 50.
    pub eps_cu_slope: f64,
    /// ea additional eccentricity minimum (mm).
    pub ea_min_mm: f64,
    /// ea = h / this.
    pub ea_div: f64,
    /// Cm = a + b·M1/M2 (§6.2.4-2 pattern): a.
    pub cm_a: f64,
    /// Cm coefficient b.
    pub cm_b: f64,
    /// ηns denominator (§6.2.4-3 pattern).
    pub eta_ns_den: f64,
    /// ζc = k·fc·Aeq/N.
    pub zeta_c_k: f64,
    /// Axial-compression factor (0.9 pattern).
    pub axial_comp_factor: f64,
    /// Shear concrete term k/(λ+1)·ft·b·h0.
    pub shear_conc_k: f64,
    /// Shear concrete coefficient cap (αcv pattern).
    pub shear_conc_cap: f64,
    /// Shear steel-web term k·fa·tw·hw (k ≈ 0.58 pattern).
    pub shear_web_k: f64,
    /// Shear axial-compression term +k·N (N capped).
    pub shear_n_comp: f64,
    /// Shear axial-tension term −k·N.
    pub shear_n_tens: f64,
    /// Axial force cap for the shear N term, k·fc·A.
    pub shear_n_cap_k: f64,
    /// Shear span ratio λ lower bound.
    pub shear_lambda_min: f64,
    /// Shear span ratio λ upper bound.
    pub shear_lambda_max: f64,
    /// Shear section limit concrete term k·βc·fc·b·h0.
    pub shear_section_k: f64,
    /// Shear section limit steel-web term k·fa·tw·hw.
    pub shear_section_web_k: f64,
    /// Axial-ratio denominator steel term k·fa·Aa (1 = SRC
    /// definition N/(fc·A + k·fa·Aa); 0 = RC definition).
    pub axial_ratio_steel_k: f64,
    /// Axial-compression-ratio limit, non-seismic / grade 0.
    pub axial_ratio_lim_g0: f64,
    /// Axial-ratio limit, seismic grade 1.
    pub axial_ratio_lim_g1: f64,
    /// Axial-ratio limit, seismic grade 2.
    pub axial_ratio_lim_g2: f64,
    /// Axial-ratio limit, seismic grade 3.
    pub axial_ratio_lim_g3: f64,
    /// Axial-ratio limit, seismic grade 4.
    pub axial_ratio_lim_g4: f64,
    /// Minimum steel-shape ratio Aa/(b·h).
    pub rho_a_min: f64,
    /// Maximum steel-shape ratio Aa/(b·h).
    pub rho_a_max: f64,
    /// Minimum total longitudinal rebar ratio.
    pub rho_s_min: f64,
    /// Maximum total longitudinal rebar ratio.
    pub rho_s_max: f64,
    /// Minimum stirrup ratio ρsv,min = k·ft/fyv.
    pub rho_sv_min_k: f64,
    /// Minimum concrete cover to the steel shape (mm).
    pub cover_shape_min: f64,
    /// Minimum rebar cover (mm).
    pub cover_min: f64,
    /// Slenderness limit l0/min(b,h).
    pub lambda_limit_l0b: f64,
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
            shear_conc_k: 1.75,
            shear_conc_cap: 0.7,
            shear_web_k: 0.58,
            shear_n_comp: 0.07,
            shear_n_tens: 0.2,
            shear_n_cap_k: 0.3,
            shear_lambda_min: 1.0,
            shear_lambda_max: 3.0,
            shear_section_k: 0.25,
            shear_section_web_k: 0.58,
            axial_ratio_steel_k: 1.0,
            axial_ratio_lim_g0: 1.05,
            axial_ratio_lim_g1: 0.70,
            axial_ratio_lim_g2: 0.80,
            axial_ratio_lim_g3: 0.90,
            axial_ratio_lim_g4: 0.95,
            rho_a_min: 0.04,
            rho_a_max: 0.15,
            rho_s_min: 0.008,
            rho_s_max: 0.05,
            rho_sv_min_k: 0.24,
            cover_shape_min: 100.0,
            cover_min: 25.0,
            lambda_limit_l0b: 30.0,
        }
    }
}

impl Coefficients {
    /// Axial-compression-ratio limit for seismic grade 0..=4
    /// (0 = non-seismic).
    pub fn axial_ratio_limit(&self, grade: u8) -> f64 {
        match grade {
            1 => self.axial_ratio_lim_g1,
            2 => self.axial_ratio_lim_g2,
            3 => self.axial_ratio_lim_g3,
            4 => self.axial_ratio_lim_g4,
            _ => self.axial_ratio_lim_g0,
        }
    }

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
            p("eps_cu_base", "εcu 基准值", "", d.eps_cu_base),
            p("eps_cu_slope", "εcu 折减斜率 /MPa", "", d.eps_cu_slope),
            p("ea_min_mm", "ea 附加偏心距最小值", "mm", d.ea_min_mm),
            p("ea_div", "ea = h/除数", "", d.ea_div),
            p("cm_a", "Cm = a+b·M1/M2 之 a", "", d.cm_a),
            p("cm_b", "Cm 系数 b", "", d.cm_b),
            p("eta_ns_den", "ηns 分母", "", d.eta_ns_den),
            p("zeta_c_k", "ζc = k·fc·Aeq/N 之 k", "", d.zeta_c_k),
            p("axial_comp_factor", "轴心受压系数", "", d.axial_comp_factor),
            p(
                "shear_conc_k",
                "受剪混凝土项 k/(λ+1)·ft·b·h0",
                "",
                d.shear_conc_k,
            ),
            p(
                "shear_conc_cap",
                "受剪混凝土系数上限 αcv",
                "",
                d.shear_conc_cap,
            ),
            p(
                "shear_web_k",
                "受剪型钢腹板项 k·fa·tw·hw",
                "",
                d.shear_web_k,
            ),
            p("shear_n_comp", "受剪轴压项 +k·N", "", d.shear_n_comp),
            p("shear_n_tens", "受剪轴拉项 −k·N", "", d.shear_n_tens),
            p("shear_n_cap_k", "受剪 N 项封顶 k·fc·A", "", d.shear_n_cap_k),
            p("shear_lambda_min", "剪跨比 λ 下限", "", d.shear_lambda_min),
            p("shear_lambda_max", "剪跨比 λ 上限", "", d.shear_lambda_max),
            p(
                "shear_section_k",
                "受剪截面限制混凝土项 k·βc·fc·b·h0",
                "",
                d.shear_section_k,
            ),
            p(
                "shear_section_web_k",
                "受剪截面限制腹板项 k·fa·tw·hw",
                "",
                d.shear_section_web_k,
            ),
            p(
                "axial_ratio_steel_k",
                "轴压比的分母型钢项 k·fa·Aa",
                "",
                d.axial_ratio_steel_k,
            ),
            p(
                "axial_ratio_lim_g0",
                "轴压比限值（非抗震）",
                "",
                d.axial_ratio_lim_g0,
            ),
            p(
                "axial_ratio_lim_g1",
                "轴压比限值（一级）",
                "",
                d.axial_ratio_lim_g1,
            ),
            p(
                "axial_ratio_lim_g2",
                "轴压比限值（二级）",
                "",
                d.axial_ratio_lim_g2,
            ),
            p(
                "axial_ratio_lim_g3",
                "轴压比限值（三级）",
                "",
                d.axial_ratio_lim_g3,
            ),
            p(
                "axial_ratio_lim_g4",
                "轴压比限值（四级）",
                "",
                d.axial_ratio_lim_g4,
            ),
            p("rho_a_min", "型钢最小含钢率", "", d.rho_a_min),
            p("rho_a_max", "型钢最大含钢率", "", d.rho_a_max),
            p("rho_s_min", "纵筋最小配筋率（全部）", "", d.rho_s_min),
            p("rho_s_max", "纵筋最大配筋率（全部）", "", d.rho_s_max),
            p("rho_sv_min_k", "最小配箍率 k·ft/fyv", "", d.rho_sv_min_k),
            p(
                "cover_shape_min",
                "型钢混凝土保护层最小厚度",
                "mm",
                d.cover_shape_min,
            ),
            p("cover_min", "纵筋保护层最小厚度", "mm", d.cover_min),
            p(
                "lambda_limit_l0b",
                "长细比限值 l0/min(b,h)",
                "",
                d.lambda_limit_l0b,
            ),
        ]
    }

    fn gb_coeff(&self) -> gb50010::Coefficients {
        gb50010::Coefficients {
            gamma0: self.gamma0,
            eps_cu_base: self.eps_cu_base,
            eps_cu_slope: self.eps_cu_slope,
            ea_min_mm: self.ea_min_mm,
            ea_div: self.ea_div,
            cm_a: self.cm_a,
            cm_b: self.cm_b,
            eta_ns_den: self.eta_ns_den,
            zeta_c_k: self.zeta_c_k,
            ..Default::default()
        }
    }
}

// ── Section / materials / forces ─────────────────────────────────────────

/// SRC section geometry (mm).  The steel shape is an I/H centred
/// horizontally; `shape_offset` shifts its centroid downward from the
/// section centroid (mm, + toward the bottom face).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Section {
    pub b: f64,
    pub h: f64,
    /// Steel shape depth hs.
    pub shape_h: f64,
    /// Steel shape flange width bs.
    pub shape_b: f64,
    /// Steel shape web thickness tw.
    pub shape_tw: f64,
    /// Steel shape flange thickness tf.
    pub shape_tf: f64,
    pub shape_offset: f64,
}

impl Section {
    pub fn concrete_area(&self) -> f64 {
        self.b * self.h
    }
    /// Steel shape area Aa (mm²).
    pub fn shape_area(&self) -> f64 {
        let hw = (self.shape_h - 2.0 * self.shape_tf).max(0.0);
        2.0 * self.shape_b * self.shape_tf + hw * self.shape_tw
    }
    /// Shape web clear height hw (mm).
    pub fn shape_hw(&self) -> f64 {
        (self.shape_h - 2.0 * self.shape_tf).max(0.0)
    }
    /// Shape centroid depth from the top face (mm).
    pub fn shape_centroid_y(&self) -> f64 {
        self.h / 2.0 + self.shape_offset
    }
    /// Concrete cover to the shape (mm): minimum of the four sides.
    pub fn shape_cover(&self) -> f64 {
        let top = self.shape_centroid_y() - self.shape_h / 2.0;
        let bot = self.h - (self.shape_centroid_y() + self.shape_h / 2.0);
        let side = (self.b - self.shape_b) / 2.0;
        top.min(bot).min(side)
    }
    /// Shape rectangles `(y0, y1, width)` from the top face.
    fn shape_rects(&self) -> [(f64, f64, f64); 3] {
        let yt = self.shape_centroid_y() - self.shape_h / 2.0;
        let tf = self.shape_tf;
        [
            (yt, yt + tf, self.shape_b),
            (yt + tf, yt + self.shape_h - tf, self.shape_tw),
            (yt + self.shape_h - tf, yt + self.shape_h, self.shape_b),
        ]
    }
    /// Shape second moment about the section strong axis (mm⁴),
    /// parallel-axis term for `shape_offset` included.
    pub fn shape_i_strong(&self) -> f64 {
        let hw = self.shape_hw();
        let i = self.shape_tw * hw.powi(3) / 12.0
            + 2.0
                * (self.shape_b * self.shape_tf.powi(3) / 12.0
                    + self.shape_b
                        * self.shape_tf
                        * ((self.shape_h - self.shape_tf) / 2.0).powi(2));
        i + self.shape_area() * self.shape_offset.powi(2)
    }
    /// Radii of gyration (strong, weak) of the gross concrete section.
    pub fn radii(&self) -> (f64, f64) {
        (self.h / 12f64.sqrt(), self.b / 12f64.sqrt())
    }
}

/// Reinforcement and design parameters of one SRC member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MemberParams {
    /// Bottom / top longitudinal rebar areas (mm²).
    pub as_bot: f64,
    pub as_top: f64,
    /// Stirrup area per spacing Av/s (mm²/mm, all legs).
    pub av_s: f64,
    /// Cover to stirrup outside (mm).
    pub cover: f64,
    /// Rebar centroid to face (mm), bottom / top.
    pub a_s: f64,
    pub a_s_top: f64,
    /// Effective lengths l0 strong / weak (mm).
    pub l0x: f64,
    pub l0y: f64,
    /// Member length (mm).
    pub length: f64,
    /// Seismic grade 0..=4 (0 = non-seismic) for the axial-ratio limit.
    pub seismic_grade: u8,
    /// Design mode: solve required rebar (symmetric when `symmetric`).
    pub design_mode: bool,
    pub symmetric: bool,
}

/// Internal forces at one design position (N tension +, M sagging +).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Forces {
    pub n: f64,
    pub m: f64,
    pub v: f64,
}

/// Material design values of one SRC member (MPa).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Materials {
    pub fcu_k: f64,
    pub fc: f64,
    pub ft: f64,
    pub ftk: f64,
    pub ec: f64,
    /// Longitudinal rebar fy / fy'.
    pub fy: f64,
    pub fy_c: f64,
    /// Stirrup fyv.
    pub fyv: f64,
    /// Rebar elastic modulus.
    pub es: f64,
    /// Steel shape design strength fa (tension = compression).
    pub fa: f64,
    /// Steel shape elastic modulus.
    pub ea_mod: f64,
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
            plain_bar: false,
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

/// SRC check kinds, in report order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CheckKind {
    Flexure,
    EccentricCompression,
    AxialCompression,
    AxialTension,
    EccentricTension,
    Shear,
    ShearSection,
    AxialRatio,
    MinReinforcement,
    Detailing,
}

impl CheckKind {
    pub const ALL: [CheckKind; 10] = [
        CheckKind::Flexure,
        CheckKind::EccentricCompression,
        CheckKind::AxialCompression,
        CheckKind::AxialTension,
        CheckKind::EccentricTension,
        CheckKind::Shear,
        CheckKind::ShearSection,
        CheckKind::AxialRatio,
        CheckKind::MinReinforcement,
        CheckKind::Detailing,
    ];
    pub fn label(self) -> &'static str {
        match self {
            CheckKind::Flexure => "SRC flexure (N–M strain compatibility)",
            CheckKind::EccentricCompression => "SRC eccentric compression (N–M)",
            CheckKind::AxialCompression => "SRC axial compression (stability φ)",
            CheckKind::AxialTension => "SRC axial tension",
            CheckKind::EccentricTension => "SRC eccentric tension (N–M)",
            CheckKind::Shear => "SRC shear (concrete+stirrup+web)",
            CheckKind::ShearSection => "SRC shear section limit",
            CheckKind::AxialRatio => "SRC axial compression ratio",
            CheckKind::MinReinforcement => "SRC steel/rebar ratios",
            CheckKind::Detailing => "SRC detailing (cover / stirrup / slenderness)",
        }
    }
    pub fn clause(self) -> &'static str {
        // JGJ 138 chapter-level references only (partial): exact
        // clause numbers are not verified against the printed text.
        match self {
            CheckKind::Flexure
            | CheckKind::EccentricCompression
            | CheckKind::AxialCompression
            | CheckKind::AxialTension
            | CheckKind::EccentricTension => "JGJ 138 normal section (partial)",
            CheckKind::Shear | CheckKind::ShearSection => "JGJ 138 shear (partial)",
            CheckKind::AxialRatio => "JGJ 138 axial ratio (partial)",
            CheckKind::MinReinforcement | CheckKind::Detailing => "JGJ 138 detailing (partial)",
        }
    }
    pub fn group(self) -> u8 {
        match self {
            CheckKind::Flexure => 0,
            CheckKind::EccentricCompression | CheckKind::AxialCompression => 1,
            CheckKind::AxialTension | CheckKind::EccentricTension => 2,
            CheckKind::Shear | CheckKind::ShearSection => 3,
            CheckKind::AxialRatio => 4,
            CheckKind::MinReinforcement | CheckKind::Detailing => 5,
        }
    }
}

/// Required reinforcement from design mode (one force set).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Required {
    pub as_bot: f64,
    pub as_top: f64,
    pub av_s: f64,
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

// ── Strain-compatibility N–M ─────────────────────────────────────────────

/// One point of the N–M interaction curve: compression-positive
/// axial capacity `nc` (N) and sagging moment capacity `mu` (N·mm)
/// about the section centroid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NmPoint {
    pub nc: f64,
    pub mu: f64,
    /// Neutral-axis depth c from the compression face (mm);
    /// `f64::INFINITY` at the pure-compression point.
    pub c: f64,
}

fn eps_cu(mat: &Materials, c: &Coefficients) -> f64 {
    (c.eps_cu_base - (mat.fcu_k - 50.0).max(0.0) * c.eps_cu_slope).max(0.002)
}

/// Fibre layers `(y, area, e_mod, f_tens, f_comp)` for rebar + shape.
/// `flip` mirrors the section for hogging (compression on the bottom
/// face): y is then measured from the bottom face.
fn fibres(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    as_bot: f64,
    as_top: f64,
    flip: bool,
) -> Vec<(f64, f64, f64, f64, f64)> {
    let y = |depth_from_top: f64| {
        if flip {
            sec.h - depth_from_top
        } else {
            depth_from_top
        }
    };
    let mut out = vec![
        (y(sec.h - par.a_s), as_bot, mat.es, mat.fy, mat.fy_c),
        (y(par.a_s_top), as_top, mat.es, mat.fy, mat.fy_c),
    ];
    for (y0, y1, w) in sec.shape_rects() {
        let n = if w > sec.shape_tw { 2 } else { 20 };
        let dy = (y1 - y0) / n as f64;
        for i in 0..n {
            let yc = y0 + (i as f64 + 0.5) * dy;
            out.push((y(yc), w * dy, mat.ea_mod, mat.fa, mat.fa));
        }
    }
    out
}

/// (nc, mu) at neutral-axis depth `c` from the compression face.
/// Moment is sagging-positive when `flip` is false, hogging magnitude
/// when true.
#[allow(clippy::too_many_arguments)]
fn nm_at_c(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    as_bot: f64,
    as_top: f64,
    flip: bool,
    c: f64,
) -> (f64, f64) {
    let ecu = eps_cu(mat, coef);
    let x = (gb50010::beta1(mat.fcu_k) * c).min(sec.h);
    let a1fc = gb50010::alpha1(mat.fcu_k) * mat.fc;
    // Concrete stress block, shape overlap subtracted strip by strip.
    let mut bounds = vec![0.0, x];
    for (y0, y1, _) in sec.shape_rects() {
        let (a, b) = if flip {
            (sec.h - y1, sec.h - y0)
        } else {
            (y0, y1)
        };
        for v in [a, b] {
            if v > 0.0 && v < x {
                bounds.push(v);
            }
        }
    }
    bounds.sort_by(|a, b| a.total_cmp(b));
    bounds.dedup();
    let (mut nc, mut mu) = (0.0, 0.0);
    for w in bounds.windows(2) {
        let (y0, y1) = (w[0], w[1]);
        let ym = 0.5 * (y0 + y1);
        let mut shape_w = 0.0f64;
        for (sy0, sy1, sw) in sec.shape_rects() {
            let (a, b) = if flip {
                (sec.h - sy1, sec.h - sy0)
            } else {
                (sy0, sy1)
            };
            if ym >= a && ym <= b {
                shape_w = shape_w.max(sw);
            }
        }
        let force = a1fc * (sec.b - shape_w).max(0.0) * (y1 - y0);
        nc += force;
        mu += force * (sec.h / 2.0 - ym);
    }
    for (y, area, e_mod, f_t, f_c) in fibres(sec, mat, par, as_bot, as_top, flip) {
        if area <= 0.0 {
            continue;
        }
        let eps = ecu * (c - y) / c; // compression +
        let sigma = (e_mod * eps).clamp(-f_t, f_c);
        let force = sigma * area;
        nc += force;
        mu += force * (sec.h / 2.0 - y);
    }
    (nc, mu)
}

/// Pure-compression capacity N0 (N, compression +), uniform strain:
/// fc·(Ac−Aa) + fy'·As,total + fa·Aa (no φ / 0.9 factor).
pub fn pure_compression(sec: &Section, mat: &Materials, par: &MemberParams) -> f64 {
    mat.fc * (sec.concrete_area() - sec.shape_area()).max(0.0)
        + mat.fy_c * (par.as_bot + par.as_top)
        + mat.fa * sec.shape_area()
}

/// Pure-tension capacity Nt (N, tension magnitude):
/// fy·As,total + fa·Aa.
pub fn pure_tension(sec: &Section, mat: &Materials, par: &MemberParams) -> f64 {
    mat.fy * (par.as_bot + par.as_top) + mat.fa * sec.shape_area()
}

/// Moment capacity Mu (N·mm, magnitude) at compression-positive
/// axial force `nc`, for sagging (`flip = false`) or hogging.
/// `None` when `nc` is outside [−Nt, N0].
pub fn moment_capacity(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    nc: f64,
    flip: bool,
) -> Option<f64> {
    moment_capacity_as(sec, mat, par, coef, par.as_bot, par.as_top, nc, flip)
}

#[allow(clippy::too_many_arguments)]
fn moment_capacity_as(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    as_bot: f64,
    as_top: f64,
    nc: f64,
    flip: bool,
) -> Option<f64> {
    let mut p = *par;
    p.as_bot = as_bot;
    p.as_top = as_top;
    if nc > pure_compression(sec, mat, &p) || nc < -pure_tension(sec, mat, &p) {
        return None;
    }
    // N(c) is non-decreasing in c; bisect on log c.
    let (mut lo, mut hi) = (1e-4f64, 1e7f64);
    let n_lo = nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, lo).0;
    let n_hi = nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, hi).0;
    if nc <= n_lo {
        return Some(
            nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, lo)
                .1
                .abs(),
        );
    }
    if nc >= n_hi {
        // Between the fibre limit (α1 block) and N0: capacity tends
        // to the pure-compression eccentricity moment (≈0 for a
        // centred shape); report the fibre-limit moment (partial).
        return Some(
            nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, hi)
                .1
                .abs(),
        );
    }
    for _ in 0..100 {
        let mid = (lo * hi).sqrt();
        if nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, mid).0 < nc {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(
        nm_at_c(sec, mat, par, coef, as_bot, as_top, flip, (lo * hi).sqrt())
            .1
            .abs(),
    )
}

/// N–M interaction curve (sagging), `n` points from pure tension to
/// pure compression, neutral-axis depth swept geometrically.
pub fn interaction_curve(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    n: usize,
) -> Vec<NmPoint> {
    let mut out = Vec::with_capacity(n + 2);
    out.push(NmPoint {
        nc: -pure_tension(sec, mat, par),
        mu: 0.0,
        c: 0.0,
    });
    let n = n.max(2);
    for i in 0..n {
        let t = i as f64 / (n - 1) as f64;
        // c from 0.02h to 20h, geometric.
        let c = sec.h * 0.02 * (1000f64).powf(t);
        let (nc, mu) = nm_at_c(sec, mat, par, coef, par.as_bot, par.as_top, false, c);
        out.push(NmPoint { nc, mu, c });
    }
    out.push(NmPoint {
        nc: pure_compression(sec, mat, par),
        mu: 0.0,
        c: f64::INFINITY,
    });
    out
}

/// Balanced neutral-axis depth (bottom rebar just yields in tension
/// at εcu), mm from the top face.
pub fn balanced_c(sec: &Section, mat: &Materials, par: &MemberParams, coef: &Coefficients) -> f64 {
    let ecu = eps_cu(mat, coef);
    let h0 = sec.h - par.a_s;
    ecu * h0 / (ecu + mat.fy / mat.es)
}

// ── Shear ────────────────────────────────────────────────────────────────

/// Shear capacity parts (N): (concrete, stirrup, steel web, axial
/// term, λ used).
pub fn shear_parts(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    nc: f64,
    m_abs: f64,
    v_abs: f64,
) -> (f64, f64, f64, f64, f64) {
    let h0 = (sec.h - par.a_s).max(1.0);
    let lambda_raw = if v_abs > 0.0 {
        m_abs / (v_abs * h0)
    } else {
        coef.shear_lambda_max
    };
    let lambda = lambda_raw.clamp(coef.shear_lambda_min, coef.shear_lambda_max);
    let alpha_cv = (coef.shear_conc_k / (lambda + 1.0)).min(coef.shear_conc_cap);
    let conc = alpha_cv * mat.ft * sec.b * h0;
    let stirrup = mat.fyv * par.av_s * h0;
    let web = coef.shear_web_k * mat.fa * sec.shape_tw * sec.shape_hw();
    let axial = if nc > 0.0 {
        coef.shear_n_comp * nc.min(coef.shear_n_cap_k * mat.fc * sec.concrete_area())
    } else {
        coef.shear_n_tens * nc // nc < 0: subtracts
    };
    (conc, stirrup, web, axial, lambda)
}

/// Shear capacity V (N).
pub fn shear_capacity(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
    nc: f64,
    m_abs: f64,
    v_abs: f64,
) -> f64 {
    let (c, s, w, a, _) = shear_parts(sec, mat, par, coef, nc, m_abs, v_abs);
    (c + s + w + a).max(0.0)
}

/// Shear section limit (N).
pub fn shear_section_limit(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    coef: &Coefficients,
) -> f64 {
    let h0 = (sec.h - par.a_s).max(1.0);
    coef.shear_section_k * gb50010::beta_c(mat.fcu_k) * mat.fc * sec.b * h0
        + coef.shear_section_web_k * mat.fa * sec.shape_tw * sec.shape_hw()
}

/// Axial compression ratio μN = Nc / (fc·A + k·fa·Aa).
pub fn axial_ratio(sec: &Section, mat: &Materials, coef: &Coefficients, nc: f64) -> f64 {
    let den = mat.fc * sec.concrete_area() + coef.axial_ratio_steel_k * mat.fa * sec.shape_area();
    if den > 0.0 { nc / den } else { f64::INFINITY }
}

// ── Member check ─────────────────────────────────────────────────────────

/// Check one SRC member.  `m_end` = (M1, M2) end moments for Cm·ηns
/// magnification (GB 50010 §6.2.4 sign convention); pass `None` to
/// check the position moment `f.m` unmagnified.
pub fn check_member(
    sec: &Section,
    mat: &Materials,
    par: &MemberParams,
    f: &Forces,
    m_end: Option<(f64, f64)>,
    coef: &Coefficients,
) -> MemberResult {
    let mut warnings: Vec<&'static str> = Vec::new();
    let mut checks: Vec<Check> = Vec::new();
    let g0 = coef.gamma0;
    let nc = -f.n * g0; // compression +
    let nt = f.n * g0;
    let area = sec.concrete_area();
    let (i_strong, i_weak) = sec.radii();
    let h0 = (sec.h - par.a_s).max(1.0);

    // Second-order magnification (Cm·ηns pattern, equivalent area
    // Aeq = A + (fa/fc)·Aa for ζc / axial ratio — partial).
    let (m_design, cm, eta_ns) = match m_end {
        Some((m1, m2)) if nc > 0.0 => {
            let a_eq = area
                + if mat.fc > 0.0 {
                    mat.fa / mat.fc * sec.shape_area()
                } else {
                    0.0
                };
            let (m, cm, eta, _) = gb50010::magnified_moment(
                m1 * g0,
                m2 * g0,
                nc,
                par.l0x,
                i_strong,
                sec.h,
                h0,
                a_eq,
                &mat.gb_materials(),
                &coef.gb_coeff(),
            );
            (m.copysign(m2), cm, eta)
        }
        _ => (f.m * g0, 1.0, 1.0),
    };
    let flip = m_design < 0.0;
    let m_abs = m_design.abs();
    let ea = coef.ea_min_mm.max(sec.h / coef.ea_div);
    let mut required = Required::default();

    // ── Normal section (N–M) ──
    if nt > 0.0 && m_abs == 0.0 {
        let cap = pure_tension(sec, mat, par);
        checks.push(Check {
            kind: CheckKind::AxialTension,
            ratio: if cap > 0.0 { nt / cap } else { f64::INFINITY },
            demand: nt,
            capacity: cap,
            detail: vec![("N(kN)", nt / 1e3), ("Aa(mm2)", sec.shape_area())],
        });
        let req = ((nt - mat.fa * sec.shape_area()) / mat.fy).max(0.0);
        required.as_bot = req / 2.0;
        required.as_top = req / 2.0;
    } else {
        let demand_m = if nc > 0.0 { m_abs + nc * ea } else { m_abs };
        let mu = moment_capacity(sec, mat, par, coef, nc, flip);
        let kind = if nt > 0.0 {
            CheckKind::EccentricTension
        } else if nc > 0.0 {
            CheckKind::EccentricCompression
        } else {
            CheckKind::Flexure
        };
        let (ratio, cap) = match mu {
            Some(mu) if mu > 0.0 => (demand_m / mu, mu),
            _ => (f64::INFINITY, 0.0),
        };
        if mu.is_none() {
            warnings.push("axial force outside the N–M interaction curve (beyond N0 / Nt)");
        }
        checks.push(Check {
            kind,
            ratio,
            demand: demand_m,
            capacity: cap,
            detail: vec![
                ("N(kN)", -nc / 1e3),
                ("M(kN·m)", m_abs / 1e6),
                ("Mu(kN·m)", cap / 1e6),
                ("Cm", cm),
                ("ηns", eta_ns),
                ("ea(mm)", ea),
            ],
        });
        if par.design_mode {
            let solve = |as_try: f64| -> f64 {
                let (ab, at) = if par.symmetric {
                    (as_try, as_try)
                } else if flip {
                    (par.as_bot, as_try)
                } else {
                    (as_try, par.as_top)
                };
                match moment_capacity_as(sec, mat, par, coef, ab, at, nc, flip) {
                    Some(mu) if mu > 0.0 => demand_m / mu,
                    _ => f64::INFINITY,
                }
            };
            let hi_max = 0.08 * area;
            if solve(0.0) <= 1.0 {
                // Shape alone carries it; minimum rebar still applies
                // (reported by the ratio check, not solved here).
            } else if solve(hi_max) > 1.0 {
                required.insufficient = true;
                if par.symmetric {
                    required.as_bot = hi_max;
                    required.as_top = hi_max;
                } else if flip {
                    required.as_top = hi_max;
                } else {
                    required.as_bot = hi_max;
                }
            } else {
                let (mut lo, mut hi) = (0.0, hi_max);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if solve(mid) > 1.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let req = 0.5 * (lo + hi);
                if par.symmetric {
                    required.as_bot = req;
                    required.as_top = req;
                } else if flip {
                    required.as_top = req;
                } else {
                    required.as_bot = req;
                }
            }
        }
    }

    // ── Axial compression with stability φ ──
    if nc > 0.0 {
        let phi = gb50010::phi_stability(par.l0x / i_strong.max(1.0))
            .min(gb50010::phi_stability(par.l0y / i_weak.max(1.0)));
        let cap = coef.axial_comp_factor * phi * pure_compression(sec, mat, par);
        checks.push(Check {
            kind: CheckKind::AxialCompression,
            ratio: if cap > 0.0 { nc / cap } else { f64::INFINITY },
            demand: nc,
            capacity: cap,
            detail: vec![
                ("φ", phi),
                ("l0x/i", par.l0x / i_strong.max(1.0)),
                ("l0y/i", par.l0y / i_weak.max(1.0)),
            ],
        });
        // Axial compression ratio by seismic grade.
        let mu_n = axial_ratio(sec, mat, coef, nc);
        let lim = coef.axial_ratio_limit(par.seismic_grade);
        checks.push(Check {
            kind: CheckKind::AxialRatio,
            ratio: if lim > 0.0 { mu_n / lim } else { f64::INFINITY },
            demand: mu_n,
            capacity: lim,
            detail: vec![
                ("μN", mu_n),
                ("limit", lim),
                ("grade", par.seismic_grade as f64),
            ],
        });
    }

    // ── Shear ──
    let v_abs = f.v.abs() * g0;
    if v_abs > 0.0 {
        let (vc, vs, vw, vn, lambda) = shear_parts(sec, mat, par, coef, nc, m_abs, v_abs);
        let cap = (vc + vs + vw + vn).max(0.0);
        checks.push(Check {
            kind: CheckKind::Shear,
            ratio: if cap > 0.0 {
                v_abs / cap
            } else {
                f64::INFINITY
            },
            demand: v_abs,
            capacity: cap,
            detail: vec![
                ("λ", lambda),
                ("Vc(kN)", vc / 1e3),
                ("Vs(kN)", vs / 1e3),
                ("Vweb(kN)", vw / 1e3),
                ("VN(kN)", vn / 1e3),
            ],
        });
        let sec_lim = shear_section_limit(sec, mat, par, coef);
        checks.push(Check {
            kind: CheckKind::ShearSection,
            ratio: if sec_lim > 0.0 {
                v_abs / sec_lim
            } else {
                f64::INFINITY
            },
            demand: v_abs,
            capacity: sec_lim,
            detail: vec![("V(kN)", v_abs / 1e3)],
        });
        if par.design_mode {
            required.av_s = ((v_abs - vc - vw - vn) / (mat.fyv * h0)).max(0.0);
        }
    }

    // ── Ratios / detailing ──
    let rho_a = sec.shape_area() / area;
    let rho_s = (par.as_bot + par.as_top) / area;
    let ratio_min = (coef.rho_a_min / rho_a.max(1e-12))
        .max(coef.rho_s_min / rho_s.max(1e-12))
        .max(rho_a / coef.rho_a_max)
        .max(rho_s / coef.rho_s_max);
    checks.push(Check {
        kind: CheckKind::MinReinforcement,
        ratio: ratio_min,
        demand: rho_a,
        capacity: coef.rho_a_min,
        detail: vec![
            ("ρa", rho_a),
            ("ρa,min", coef.rho_a_min),
            ("ρa,max", coef.rho_a_max),
            ("ρs", rho_s),
            ("ρs,min", coef.rho_s_min),
            ("ρs,max", coef.rho_s_max),
        ],
    });
    let rho_sv = if sec.b > 0.0 { par.av_s / sec.b } else { 0.0 };
    let rho_sv_min = coef.rho_sv_min_k * mat.ft / mat.fyv.max(1.0);
    let lam = par.l0x.max(par.l0y) / sec.b.min(sec.h).max(1.0);
    let ratio_det = (coef.cover_shape_min / sec.shape_cover().max(1e-9))
        .max(coef.cover_min / par.cover.max(1e-9))
        .max(rho_sv_min / rho_sv.max(1e-12))
        .max(lam / coef.lambda_limit_l0b);
    checks.push(Check {
        kind: CheckKind::Detailing,
        ratio: ratio_det,
        demand: sec.shape_cover(),
        capacity: coef.cover_shape_min,
        detail: vec![
            ("shape cover(mm)", sec.shape_cover()),
            ("cover(mm)", par.cover),
            ("ρsv", rho_sv),
            ("ρsv,min", rho_sv_min),
            ("l0/min(b,h)", lam),
        ],
    });

    MemberResult {
        checks,
        warnings,
        required,
    }
}

#[cfg(test)]
#[path = "src_design_tests.rs"]
mod tests;
