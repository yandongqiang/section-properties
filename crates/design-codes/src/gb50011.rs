//! GB 50011-2010 《建筑抗震设计规范》(2016 partial revision noted) seismic
//! design checks (seismic round, 2026-12; the legacy-main implementation
//! was reference only).
//!
//! Pure functions: seismic parameters (αmax / Tg / damping), seismic
//! grade determination, global checks (inter-storey drift, minimum
//! seismic shear coefficient 剪重比, axial compression ratio), capacity
//! design magnification factors （强柱弱梁 ηc / 强剪弱弯 ηvc·ηvb / 节点
//! 核心区）, RC detailing limits (stirrup spacing/diameter/volume ratio,
//! longitudinal ratio limits, beam compression-zone height) and steel
//! seismic limits (slenderness, plate width–thickness).  The app collects
//! storey/member data and forces and loops over members.
//!
//! **Units:** SI (m, N, Pa) at this layer unless a name says `_mm`;
//! ratios are dimensionless.  Axial force for the axial compression
//! ratio is compression positive here (callers convert).
//!
//! Verification status: **all table values are partial** — transcribed
//! from secondary sources / memory of GB 50011-2010 (2016 partial
//! revision) without the printed standard at hand; clause numbers are
//! given only where the location is well established and must be
//! re-checked by the user against the printed text (yan's photos of the
//! relevant pages would upgrade them, as with GB 50005 φ).  Every value
//! is a GUI-editable coefficient with the default shown, see
//! [`Coefficients::provenance`].
//!
//! Deferred (honest): masonry & timber seismic, foundation seismic and
//! (performance-based summary + isolation/damping devices are in
//! [`crate::isolation`], F3, partial)
//! liquefaction, time-history design combinations beyond the existing
//! analysis round, wall boundary-element design (flag only).

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC: &str = "GB 50011-2010 (2016 partial revision) table value from secondary sources / memory — re-check against the printed standard";

// ── Classification enums ─────────────────────────────────────────────────

/// Fortification intensity （设防烈度） with design basic acceleration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Intensity {
    I6,
    /// 7度 0.10g
    I7,
    /// 7度 0.15g
    I7_15,
    /// 8度 0.20g
    I8,
    /// 8度 0.30g
    I8_30,
    I9,
}

impl Intensity {
    pub fn all() -> [Intensity; 6] {
        [
            Intensity::I6,
            Intensity::I7,
            Intensity::I7_15,
            Intensity::I8,
            Intensity::I8_30,
            Intensity::I9,
        ]
    }
    /// Numeric degree (7.5-style halves are NOT used; 0.15g stays 7).
    pub fn degree(self) -> f64 {
        match self {
            Intensity::I6 => 6.0,
            Intensity::I7 | Intensity::I7_15 => 7.0,
            Intensity::I8 | Intensity::I8_30 => 8.0,
            Intensity::I9 => 9.0,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Intensity::I6 => "6",
            Intensity::I7 => "7 (0.10g)",
            Intensity::I7_15 => "7 (0.15g)",
            Intensity::I8 => "8 (0.20g)",
            Intensity::I8_30 => "8 (0.30g)",
            Intensity::I9 => "9",
        }
    }
    pub fn from_index(i: usize) -> Intensity {
        Intensity::all()[i.min(5)]
    }
    pub fn index(self) -> usize {
        Intensity::all().iter().position(|&x| x == self).unwrap()
    }
}

/// Site class （场地类别） I0 / I1 / II / III / IV.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SiteClass {
    I0,
    I1,
    II,
    III,
    IV,
}

impl SiteClass {
    pub fn all() -> [SiteClass; 5] {
        [
            SiteClass::I0,
            SiteClass::I1,
            SiteClass::II,
            SiteClass::III,
            SiteClass::IV,
        ]
    }
    pub fn label(self) -> &'static str {
        match self {
            SiteClass::I0 => "I0",
            SiteClass::I1 => "I1",
            SiteClass::II => "II",
            SiteClass::III => "III",
            SiteClass::IV => "IV",
        }
    }
    pub fn from_index(i: usize) -> SiteClass {
        SiteClass::all()[i.min(4)]
    }
    pub fn index(self) -> usize {
        SiteClass::all().iter().position(|&x| x == self).unwrap()
    }
}

/// Structural system （结构体系） for grade / drift-limit determination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum System {
    /// RC frame 框架
    Frame,
    /// Frame–shear wall 框架-剪力墙
    FrameWall,
    /// Shear wall 剪力墙
    Wall,
    /// Frame–core tube 框架-核心筒
    FrameCore,
    /// Core tube / tube-in-tube 筒体
    Core,
    /// Frame-supported （框支） storey system
    FrameSupported,
    /// Multi-storey steel frame 多层钢框架
    SteelFrame,
}

impl System {
    pub fn all() -> [System; 7] {
        [
            System::Frame,
            System::FrameWall,
            System::Wall,
            System::FrameCore,
            System::Core,
            System::FrameSupported,
            System::SteelFrame,
        ]
    }
    pub fn from_index(i: usize) -> System {
        System::all()[i.min(6)]
    }
    pub fn index(self) -> usize {
        System::all().iter().position(|&x| x == self).unwrap()
    }
    pub fn is_steel(self) -> bool {
        matches!(self, System::SteelFrame)
    }
}

/// Seismic grade （抗震等级） 1 (highest) .. 4; 0 = not applicable.
pub type Grade = u8;

// ── Coefficients ─────────────────────────────────────────────────────────

/// Every code value used below, GUI-editable.  Defaults are the
/// (partial, secondary-source) GB 50011 values.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    // αmax frequent earthquake, Table 5.1.4-1 (partial)
    pub alpha_max_freq_6: f64,
    pub alpha_max_freq_7: f64,
    pub alpha_max_freq_7_15: f64,
    pub alpha_max_freq_8: f64,
    pub alpha_max_freq_8_30: f64,
    pub alpha_max_freq_9: f64,
    // αmax rare earthquake, Table 5.1.4-1 (partial)
    pub alpha_max_rare_6: f64,
    pub alpha_max_rare_7: f64,
    pub alpha_max_rare_7_15: f64,
    pub alpha_max_rare_8: f64,
    pub alpha_max_rare_8_30: f64,
    pub alpha_max_rare_9: f64,
    /// Rare-earthquake Tg increment (s), §5.1.4 note (partial).
    pub tg_rare_add: f64,
    // Damping ratios §5.1.5 / §8.2.2 (partial)
    pub zeta_rc: f64,
    pub zeta_steel_low: f64,
    pub zeta_steel_high: f64,
    /// Storey count above which the lower steel damping applies.
    pub zeta_steel_storeys: f64,
    // Elastic inter-storey drift limits (denominator), Table 5.5.1 (partial)
    pub drift_el_frame: f64,
    pub drift_el_frame_wall: f64,
    pub drift_el_wall: f64,
    pub drift_el_frame_supported: f64,
    pub drift_el_steel: f64,
    // Elastoplastic drift limits (denominator), Table 5.5.5 (partial)
    pub drift_ep_frame: f64,
    pub drift_ep_frame_wall: f64,
    pub drift_ep_wall: f64,
    pub drift_ep_frame_supported: f64,
    pub drift_ep_steel: f64,
    // Minimum seismic shear coefficient, Table 5.2.5 (partial)
    pub shear_coeff_7: f64,
    pub shear_coeff_7_15: f64,
    pub shear_coeff_8: f64,
    pub shear_coeff_8_30: f64,
    pub shear_coeff_9: f64,
    /// Long-period reduction factor for the shear coefficient (partial).
    pub shear_coeff_long_factor: f64,
    /// Period (s) above which the long-period reduction applies.
    pub shear_coeff_long_period: f64,
    // Axial compression ratio limits, Tables 6.3.6 / 6.4.2 (partial)
    pub axial_ratio_col_g1: f64,
    pub axial_ratio_col_g2: f64,
    pub axial_ratio_col_g3: f64,
    pub axial_ratio_col_g4: f64,
    pub axial_ratio_wall_g1_9: f64,
    pub axial_ratio_wall_g1: f64,
    pub axial_ratio_wall_g23: f64,
    // Capacity design magnification, §6.2 (partial)
    pub eta_c_g1: f64,
    pub eta_c_g2: f64,
    pub eta_c_g3: f64,
    pub eta_c_g4: f64,
    pub eta_vc_g1: f64,
    pub eta_vc_g2: f64,
    pub eta_vc_g3: f64,
    pub eta_vc_g4: f64,
    pub eta_vb_g1: f64,
    pub eta_vb_g2: f64,
    pub eta_vb_g3: f64,
    pub eta_vb_g4: f64,
    pub eta_jb_g1: f64,
    pub eta_jb_g2: f64,
    pub eta_jb_g3: f64,
    pub eta_jb_g4: f64,
    /// Joint core shear capacity coefficient (1/γRE)·k·ηj·ft·bj·hj form:
    /// k in Vj ≤ k·ft·bj·hj (partial, simplified from §6.2.6/App. D).
    pub joint_core_k: f64,
    /// Seismic adjustment factor γRE for joint core / shear (partial).
    pub gamma_re_shear: f64,
    // RC detailing (partial)
    /// Beam longitudinal ratio maximum (§6.3.3, 2.5%).
    pub beam_rho_max: f64,
    /// Beam compression-zone height ratio ξ limit, grade 1 / 2-3.
    pub beam_xi_g1: f64,
    pub beam_xi_g23: f64,
    /// Column longitudinal ratio minimum, middle/side columns by grade.
    pub col_rho_min_g1: f64,
    pub col_rho_min_g2: f64,
    pub col_rho_min_g3: f64,
    pub col_rho_min_g4: f64,
    /// Corner-column increment over middle columns (partial).
    pub col_rho_min_corner_add: f64,
    /// Column longitudinal ratio maximum (5%, partial).
    pub col_rho_max: f64,
    /// Beam longitudinal ratio minimum at supports / midspan, grade 1..4
    /// collapsed to two editable values (partial, Table 6.3.2-1).
    pub beam_rho_min_support: f64,
    pub beam_rho_min_midspan: f64,
    // Steel seismic limits (partial, §8.3)
    /// Frame column slenderness limit.
    pub steel_col_slenderness: f64,
    /// Bracing slenderness limit.
    pub steel_brace_slenderness: f64,
    /// Beam flange width–thickness coefficient k in b/t ≤ k·√(235/fy),
    /// grades 1..4 (Table 8.3.2, partial).
    pub steel_beam_flange_k_g1: f64,
    pub steel_beam_flange_k_g2: f64,
    pub steel_beam_flange_k_g3: f64,
    pub steel_beam_flange_k_g4: f64,
    /// Column flange width–thickness coefficient by grade (partial).
    pub steel_col_flange_k_g1: f64,
    pub steel_col_flange_k_g2: f64,
    pub steel_col_flange_k_g3: f64,
    pub steel_col_flange_k_g4: f64,
    /// Beam web height–thickness coefficient by grade (partial).
    pub steel_beam_web_k_g1: f64,
    pub steel_beam_web_k_g2: f64,
    pub steel_beam_web_k_g3: f64,
    pub steel_beam_web_k_g4: f64,
    /// Column web height–thickness base coefficient (partial; the code
    /// table also depends on the axial ratio — not modelled).
    pub steel_col_web_k: f64,
    // Grade determination height thresholds (m), Table 6.1.2 (partial)
    pub grade_height_frame: f64,
    pub grade_height_frame_wall: f64,
    pub grade_height_wall: f64,
    pub grade_height_frame_core: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Coefficients {
            alpha_max_freq_6: 0.04,
            alpha_max_freq_7: 0.08,
            alpha_max_freq_7_15: 0.12,
            alpha_max_freq_8: 0.16,
            alpha_max_freq_8_30: 0.24,
            alpha_max_freq_9: 0.32,
            alpha_max_rare_6: 0.28,
            alpha_max_rare_7: 0.50,
            alpha_max_rare_7_15: 0.72,
            alpha_max_rare_8: 0.90,
            alpha_max_rare_8_30: 1.20,
            alpha_max_rare_9: 1.40,
            tg_rare_add: 0.05,
            zeta_rc: 0.05,
            zeta_steel_low: 0.035,
            zeta_steel_high: 0.02,
            zeta_steel_storeys: 12.0,
            drift_el_frame: 550.0,
            drift_el_frame_wall: 800.0,
            drift_el_wall: 1000.0,
            drift_el_frame_supported: 1000.0,
            drift_el_steel: 250.0,
            drift_ep_frame: 50.0,
            drift_ep_frame_wall: 100.0,
            drift_ep_wall: 120.0,
            drift_ep_frame_supported: 120.0,
            drift_ep_steel: 50.0,
            shear_coeff_7: 0.016,
            shear_coeff_7_15: 0.024,
            shear_coeff_8: 0.032,
            shear_coeff_8_30: 0.048,
            shear_coeff_9: 0.064,
            shear_coeff_long_factor: 0.75,
            shear_coeff_long_period: 5.0,
            axial_ratio_col_g1: 0.65,
            axial_ratio_col_g2: 0.75,
            axial_ratio_col_g3: 0.85,
            axial_ratio_col_g4: 0.90,
            axial_ratio_wall_g1_9: 0.4,
            axial_ratio_wall_g1: 0.5,
            axial_ratio_wall_g23: 0.6,
            eta_c_g1: 1.7,
            eta_c_g2: 1.5,
            eta_c_g3: 1.3,
            eta_c_g4: 1.2,
            eta_vc_g1: 1.5,
            eta_vc_g2: 1.3,
            eta_vc_g3: 1.2,
            eta_vc_g4: 1.1,
            eta_vb_g1: 1.3,
            eta_vb_g2: 1.2,
            eta_vb_g3: 1.1,
            eta_vb_g4: 1.0,
            eta_jb_g1: 1.35,
            eta_jb_g2: 1.2,
            eta_jb_g3: 1.1,
            eta_jb_g4: 1.0,
            joint_core_k: 1.1,
            gamma_re_shear: 0.85,
            beam_rho_max: 0.025,
            beam_xi_g1: 0.25,
            beam_xi_g23: 0.35,
            col_rho_min_g1: 0.010,
            col_rho_min_g2: 0.008,
            col_rho_min_g3: 0.007,
            col_rho_min_g4: 0.006,
            col_rho_min_corner_add: 0.002,
            col_rho_max: 0.05,
            beam_rho_min_support: 0.0030,
            beam_rho_min_midspan: 0.0025,
            steel_col_slenderness: 120.0,
            steel_brace_slenderness: 120.0,
            steel_beam_flange_k_g1: 9.0,
            steel_beam_flange_k_g2: 10.0,
            steel_beam_flange_k_g3: 11.0,
            steel_beam_flange_k_g4: 13.0,
            steel_col_flange_k_g1: 10.0,
            steel_col_flange_k_g2: 11.0,
            steel_col_flange_k_g3: 12.0,
            steel_col_flange_k_g4: 13.0,
            steel_beam_web_k_g1: 65.0,
            steel_beam_web_k_g2: 72.0,
            steel_beam_web_k_g3: 80.0,
            steel_beam_web_k_g4: 85.0,
            steel_col_web_k: 43.0,
            grade_height_frame: 24.0,
            grade_height_frame_wall: 60.0,
            grade_height_wall: 80.0,
            grade_height_frame_core: 60.0,
        }
    }
}

impl Coefficients {
    /// Provenance of every coefficient (all partial — see module docs).
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Coefficients::default();
        let p = |key, label, unit, default| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source: SRC,
        };
        vec![
            p("alpha_max_freq_6", "αmax 多遇 6度", "", d.alpha_max_freq_6),
            p(
                "alpha_max_freq_7",
                "αmax 多遇 7度0.10g",
                "",
                d.alpha_max_freq_7,
            ),
            p(
                "alpha_max_freq_7_15",
                "αmax 多遇 7度0.15g",
                "",
                d.alpha_max_freq_7_15,
            ),
            p(
                "alpha_max_freq_8",
                "αmax 多遇 8度0.20g",
                "",
                d.alpha_max_freq_8,
            ),
            p(
                "alpha_max_freq_8_30",
                "αmax 多遇 8度0.30g",
                "",
                d.alpha_max_freq_8_30,
            ),
            p("alpha_max_freq_9", "αmax 多遇 9度", "", d.alpha_max_freq_9),
            p("alpha_max_rare_6", "αmax 罕遇 6度", "", d.alpha_max_rare_6),
            p(
                "alpha_max_rare_7",
                "αmax 罕遇 7度0.10g",
                "",
                d.alpha_max_rare_7,
            ),
            p(
                "alpha_max_rare_7_15",
                "αmax 罕遇 7度0.15g",
                "",
                d.alpha_max_rare_7_15,
            ),
            p(
                "alpha_max_rare_8",
                "αmax 罕遇 8度0.20g",
                "",
                d.alpha_max_rare_8,
            ),
            p(
                "alpha_max_rare_8_30",
                "αmax 罕遇 8度0.30g",
                "",
                d.alpha_max_rare_8_30,
            ),
            p("alpha_max_rare_9", "αmax 罕遇 9度", "", d.alpha_max_rare_9),
            p("tg_rare_add", "罕遇 Tg 增量", "s", d.tg_rare_add),
            p("zeta_rc", "阻尼比 混凝土", "", d.zeta_rc),
            p("zeta_steel_low", "阻尼比 钢(≤12层)", "", d.zeta_steel_low),
            p("zeta_steel_high", "阻尼比 钢(>12层)", "", d.zeta_steel_high),
            p(
                "zeta_steel_storeys",
                "钢阻尼分界层数",
                "",
                d.zeta_steel_storeys,
            ),
            p(
                "drift_el_frame",
                "弹性层间位移角限值分母 框架",
                "",
                d.drift_el_frame,
            ),
            p(
                "drift_el_frame_wall",
                "弹性层间位移角限值分母 框剪/框筒",
                "",
                d.drift_el_frame_wall,
            ),
            p(
                "drift_el_wall",
                "弹性层间位移角限值分母 剪力墙/筒体",
                "",
                d.drift_el_wall,
            ),
            p(
                "drift_el_frame_supported",
                "弹性层间位移角限值分母 框支层",
                "",
                d.drift_el_frame_supported,
            ),
            p(
                "drift_el_steel",
                "弹性层间位移角限值分母 多层钢",
                "",
                d.drift_el_steel,
            ),
            p(
                "drift_ep_frame",
                "弹塑性层间位移角限值分母 框架",
                "",
                d.drift_ep_frame,
            ),
            p(
                "drift_ep_frame_wall",
                "弹塑性层间位移角限值分母 框剪/框筒",
                "",
                d.drift_ep_frame_wall,
            ),
            p(
                "drift_ep_wall",
                "弹塑性层间位移角限值分母 剪力墙/筒体",
                "",
                d.drift_ep_wall,
            ),
            p(
                "drift_ep_frame_supported",
                "弹塑性层间位移角限值分母 框支层",
                "",
                d.drift_ep_frame_supported,
            ),
            p(
                "drift_ep_steel",
                "弹塑性层间位移角限值分母 多层钢",
                "",
                d.drift_ep_steel,
            ),
            p("shear_coeff_7", "最小剪重比 7度0.10g", "", d.shear_coeff_7),
            p(
                "shear_coeff_7_15",
                "最小剪重比 7度0.15g",
                "",
                d.shear_coeff_7_15,
            ),
            p("shear_coeff_8", "最小剪重比 8度0.20g", "", d.shear_coeff_8),
            p(
                "shear_coeff_8_30",
                "最小剪重比 8度0.30g",
                "",
                d.shear_coeff_8_30,
            ),
            p("shear_coeff_9", "最小剪重比 9度", "", d.shear_coeff_9),
            p(
                "shear_coeff_long_factor",
                "剪重比长周期折减",
                "",
                d.shear_coeff_long_factor,
            ),
            p(
                "shear_coeff_long_period",
                "剪重比长周期界限",
                "s",
                d.shear_coeff_long_period,
            ),
            p(
                "axial_ratio_col_g1",
                "柱轴压比限值 一级",
                "",
                d.axial_ratio_col_g1,
            ),
            p(
                "axial_ratio_col_g2",
                "柱轴压比限值 二级",
                "",
                d.axial_ratio_col_g2,
            ),
            p(
                "axial_ratio_col_g3",
                "柱轴压比限值 三级",
                "",
                d.axial_ratio_col_g3,
            ),
            p(
                "axial_ratio_col_g4",
                "柱轴压比限值 四级",
                "",
                d.axial_ratio_col_g4,
            ),
            p(
                "axial_ratio_wall_g1_9",
                "墙轴压比限值 一级(9度)",
                "",
                d.axial_ratio_wall_g1_9,
            ),
            p(
                "axial_ratio_wall_g1",
                "墙轴压比限值 一级(7/8度)",
                "",
                d.axial_ratio_wall_g1,
            ),
            p(
                "axial_ratio_wall_g23",
                "墙轴压比限值 二/三级",
                "",
                d.axial_ratio_wall_g23,
            ),
            p("eta_c_g1", "ηc 强柱弱梁 一级", "", d.eta_c_g1),
            p("eta_c_g2", "ηc 强柱弱梁 二级", "", d.eta_c_g2),
            p("eta_c_g3", "ηc 强柱弱梁 三级", "", d.eta_c_g3),
            p("eta_c_g4", "ηc 强柱弱梁 四级", "", d.eta_c_g4),
            p("eta_vc_g1", "ηvc 柱剪力放大 一级", "", d.eta_vc_g1),
            p("eta_vc_g2", "ηvc 柱剪力放大 二级", "", d.eta_vc_g2),
            p("eta_vc_g3", "ηvc 柱剪力放大 三级", "", d.eta_vc_g3),
            p("eta_vc_g4", "ηvc 柱剪力放大 四级", "", d.eta_vc_g4),
            p("eta_vb_g1", "ηvb 梁剪力放大 一级", "", d.eta_vb_g1),
            p("eta_vb_g2", "ηvb 梁剪力放大 二级", "", d.eta_vb_g2),
            p("eta_vb_g3", "ηvb 梁剪力放大 三级", "", d.eta_vb_g3),
            p("eta_vb_g4", "ηvb 梁剪力放大 四级", "", d.eta_vb_g4),
            p("eta_jb_g1", "ηjb 节点剪力放大 一级", "", d.eta_jb_g1),
            p("eta_jb_g2", "ηjb 节点剪力放大 二级", "", d.eta_jb_g2),
            p("eta_jb_g3", "ηjb 节点剪力放大 三级", "", d.eta_jb_g3),
            p("eta_jb_g4", "ηjb 节点剪力放大 四级", "", d.eta_jb_g4),
            p("joint_core_k", "节点核心区受剪系数 k", "", d.joint_core_k),
            p("gamma_re_shear", "γRE 受剪", "", d.gamma_re_shear),
            p("beam_rho_max", "梁纵筋率最大值", "", d.beam_rho_max),
            p("beam_xi_g1", "梁受压区高度比限值 一级", "", d.beam_xi_g1),
            p(
                "beam_xi_g23",
                "梁受压区高度比限值 二/三级",
                "",
                d.beam_xi_g23,
            ),
            p(
                "col_rho_min_g1",
                "柱纵筋率最小值 一级",
                "",
                d.col_rho_min_g1,
            ),
            p(
                "col_rho_min_g2",
                "柱纵筋率最小值 二级",
                "",
                d.col_rho_min_g2,
            ),
            p(
                "col_rho_min_g3",
                "柱纵筋率最小值 三级",
                "",
                d.col_rho_min_g3,
            ),
            p(
                "col_rho_min_g4",
                "柱纵筋率最小值 四级",
                "",
                d.col_rho_min_g4,
            ),
            p(
                "col_rho_min_corner_add",
                "角柱纵筋率增量",
                "",
                d.col_rho_min_corner_add,
            ),
            p("col_rho_max", "柱纵筋率最大值", "", d.col_rho_max),
            p(
                "beam_rho_min_support",
                "梁纵筋率最小值 支座",
                "",
                d.beam_rho_min_support,
            ),
            p(
                "beam_rho_min_midspan",
                "梁纵筋率最小值 跨中",
                "",
                d.beam_rho_min_midspan,
            ),
            p(
                "steel_col_slenderness",
                "钢框架柱长细比限值",
                "",
                d.steel_col_slenderness,
            ),
            p(
                "steel_brace_slenderness",
                "钢支撑长细比限值",
                "",
                d.steel_brace_slenderness,
            ),
            p(
                "steel_beam_flange_k_g1",
                "钢梁翼缘宽厚比系数 一级",
                "",
                d.steel_beam_flange_k_g1,
            ),
            p(
                "steel_beam_flange_k_g2",
                "钢梁翼缘宽厚比系数 二级",
                "",
                d.steel_beam_flange_k_g2,
            ),
            p(
                "steel_beam_flange_k_g3",
                "钢梁翼缘宽厚比系数 三级",
                "",
                d.steel_beam_flange_k_g3,
            ),
            p(
                "steel_beam_flange_k_g4",
                "钢梁翼缘宽厚比系数 四级",
                "",
                d.steel_beam_flange_k_g4,
            ),
            p(
                "steel_col_flange_k_g1",
                "钢柱翼缘宽厚比系数 一级",
                "",
                d.steel_col_flange_k_g1,
            ),
            p(
                "steel_col_flange_k_g2",
                "钢柱翼缘宽厚比系数 二级",
                "",
                d.steel_col_flange_k_g2,
            ),
            p(
                "steel_col_flange_k_g3",
                "钢柱翼缘宽厚比系数 三级",
                "",
                d.steel_col_flange_k_g3,
            ),
            p(
                "steel_col_flange_k_g4",
                "钢柱翼缘宽厚比系数 四级",
                "",
                d.steel_col_flange_k_g4,
            ),
            p(
                "steel_beam_web_k_g1",
                "钢梁腹板高厚比系数 一级",
                "",
                d.steel_beam_web_k_g1,
            ),
            p(
                "steel_beam_web_k_g2",
                "钢梁腹板高厚比系数 二级",
                "",
                d.steel_beam_web_k_g2,
            ),
            p(
                "steel_beam_web_k_g3",
                "钢梁腹板高厚比系数 三级",
                "",
                d.steel_beam_web_k_g3,
            ),
            p(
                "steel_beam_web_k_g4",
                "钢梁腹板高厚比系数 四级",
                "",
                d.steel_beam_web_k_g4,
            ),
            p(
                "steel_col_web_k",
                "钢柱腹板高厚比系数",
                "",
                d.steel_col_web_k,
            ),
            p(
                "grade_height_frame",
                "等级高度界限 框架",
                "m",
                d.grade_height_frame,
            ),
            p(
                "grade_height_frame_wall",
                "等级高度界限 框剪",
                "m",
                d.grade_height_frame_wall,
            ),
            p(
                "grade_height_wall",
                "等级高度界限 剪力墙",
                "m",
                d.grade_height_wall,
            ),
            p(
                "grade_height_frame_core",
                "等级高度界限 框筒",
                "m",
                d.grade_height_frame_core,
            ),
        ]
    }
}

fn by_grade(g: Grade, v: [f64; 4]) -> f64 {
    match g {
        1 => v[0],
        2 => v[1],
        3 => v[2],
        _ => v[3],
    }
}

// ── Seismic parameters ───────────────────────────────────────────────────

/// αmax for frequent (`rare = false`) or rare earthquake (Table 5.1.4-1).
pub fn alpha_max(c: &Coefficients, i: Intensity, rare: bool) -> f64 {
    if rare {
        match i {
            Intensity::I6 => c.alpha_max_rare_6,
            Intensity::I7 => c.alpha_max_rare_7,
            Intensity::I7_15 => c.alpha_max_rare_7_15,
            Intensity::I8 => c.alpha_max_rare_8,
            Intensity::I8_30 => c.alpha_max_rare_8_30,
            Intensity::I9 => c.alpha_max_rare_9,
        }
    } else {
        match i {
            Intensity::I6 => c.alpha_max_freq_6,
            Intensity::I7 => c.alpha_max_freq_7,
            Intensity::I7_15 => c.alpha_max_freq_7_15,
            Intensity::I8 => c.alpha_max_freq_8,
            Intensity::I8_30 => c.alpha_max_freq_8_30,
            Intensity::I9 => c.alpha_max_freq_9,
        }
    }
}

/// Characteristic period Tg (s), Table 5.1.4-2 by site class and design
/// earthquake group (1/2/3); rare earthquake adds `tg_rare_add`.
/// Table body is partial (secondary source) like every value here.
pub fn tg(c: &Coefficients, site: SiteClass, group: u8, rare: bool) -> f64 {
    // rows I0/I1/II/III/IV, columns group 1/2/3
    let table = [
        [0.20, 0.25, 0.30],
        [0.25, 0.30, 0.35],
        [0.35, 0.40, 0.45],
        [0.45, 0.55, 0.65],
        [0.65, 0.75, 0.90],
    ];
    let base = table[site.index()][(group.clamp(1, 3) - 1) as usize];
    if rare { base + c.tg_rare_add } else { base }
}

/// Default damping ratio by system / storey count (partial).
pub fn damping(c: &Coefficients, system: System, storeys: usize) -> f64 {
    if system.is_steel() {
        if (storeys as f64) > c.zeta_steel_storeys {
            c.zeta_steel_high
        } else {
            c.zeta_steel_low
        }
    } else {
        c.zeta_rc
    }
}

/// Seismic grade from system / intensity / height (Table 6.1.2,
/// simplified + partial: height threshold per system, grade steps with
/// intensity; frame-supported and core use the frame-wall row).
pub fn seismic_grade(c: &Coefficients, system: System, i: Intensity, height_m: f64) -> Grade {
    let threshold = match system {
        System::Frame | System::SteelFrame => c.grade_height_frame,
        System::FrameWall | System::FrameSupported => c.grade_height_frame_wall,
        System::Wall => c.grade_height_wall,
        System::FrameCore | System::Core => c.grade_height_frame_core,
    };
    let tall = height_m > threshold;
    // Base grade at 7度 low-rise by system (partial simplification).
    let base: i32 = match system {
        System::Frame | System::SteelFrame => 3,
        System::FrameWall | System::FrameCore | System::Core => 2,
        System::Wall => 2,
        System::FrameSupported => 2,
    };
    let deg = i.degree() as i32;
    let mut g = base + (7 - deg) - if tall { 1 } else { 0 };
    if deg >= 9 {
        g = 1;
    }
    g.clamp(1, 4) as Grade
}

// ── Global checks ────────────────────────────────────────────────────────

/// Inter-storey drift angle limit (rad) by system; `rare` selects the
/// elastoplastic limit (Tables 5.5.1 / 5.5.5, partial).
pub fn drift_limit(c: &Coefficients, system: System, rare: bool) -> f64 {
    let den = if rare {
        match system {
            System::Frame => c.drift_ep_frame,
            System::FrameWall | System::FrameCore => c.drift_ep_frame_wall,
            System::Wall | System::Core => c.drift_ep_wall,
            System::FrameSupported => c.drift_ep_frame_supported,
            System::SteelFrame => c.drift_ep_steel,
        }
    } else {
        match system {
            System::Frame => c.drift_el_frame,
            System::FrameWall | System::FrameCore => c.drift_el_frame_wall,
            System::Wall | System::Core => c.drift_el_wall,
            System::FrameSupported => c.drift_el_frame_supported,
            System::SteelFrame => c.drift_el_steel,
        }
    };
    if den > 0.0 { 1.0 / den } else { f64::INFINITY }
}

/// Minimum seismic shear coefficient λ (Table 5.2.5, partial);
/// 6度 has no minimum (0).  Long-period reduction beyond
/// `shear_coeff_long_period`.
pub fn min_shear_coeff(c: &Coefficients, i: Intensity, period_s: f64) -> f64 {
    let base = match i {
        Intensity::I6 => 0.0,
        Intensity::I7 => c.shear_coeff_7,
        Intensity::I7_15 => c.shear_coeff_7_15,
        Intensity::I8 => c.shear_coeff_8,
        Intensity::I8_30 => c.shear_coeff_8_30,
        Intensity::I9 => c.shear_coeff_9,
    };
    if period_s > c.shear_coeff_long_period {
        base * c.shear_coeff_long_factor
    } else {
        base
    }
}

/// Axial compression ratio limit for a column (Table 6.3.6) or wall
/// (Table 6.4.2), partial.  `wall` selects the wall row.
pub fn axial_ratio_limit(c: &Coefficients, grade: Grade, wall: bool, i: Intensity) -> f64 {
    if wall {
        match grade {
            1 => {
                if i.degree() >= 9.0 {
                    c.axial_ratio_wall_g1_9
                } else {
                    c.axial_ratio_wall_g1
                }
            }
            _ => c.axial_ratio_wall_g23,
        }
    } else {
        by_grade(
            grade,
            [
                c.axial_ratio_col_g1,
                c.axial_ratio_col_g2,
                c.axial_ratio_col_g3,
                c.axial_ratio_col_g4,
            ],
        )
    }
}

/// Axial compression ratio μN = N / (fc·A); N compression positive (N),
/// fc in Pa, A in m².
pub fn axial_ratio(n_comp: f64, fc_pa: f64, area_m2: f64) -> f64 {
    if fc_pa > 0.0 && area_m2 > 0.0 {
        n_comp / (fc_pa * area_m2)
    } else {
        f64::NAN
    }
}

// ── Capacity design magnification ────────────────────────────────────────

/// ηc column-end moment magnification （强柱弱梁， §6.2.2, partial).
pub fn eta_c(c: &Coefficients, g: Grade) -> f64 {
    by_grade(g, [c.eta_c_g1, c.eta_c_g2, c.eta_c_g3, c.eta_c_g4])
}
/// ηvc column shear magnification （强剪弱弯， §6.2.5, partial).
pub fn eta_vc(c: &Coefficients, g: Grade) -> f64 {
    by_grade(g, [c.eta_vc_g1, c.eta_vc_g2, c.eta_vc_g3, c.eta_vc_g4])
}
/// ηvb beam shear magnification （强剪弱弯， §6.2.4, partial).
pub fn eta_vb(c: &Coefficients, g: Grade) -> f64 {
    by_grade(g, [c.eta_vb_g1, c.eta_vb_g2, c.eta_vb_g3, c.eta_vb_g4])
}
/// ηjb joint-core shear magnification (§6.2.6, partial).
pub fn eta_jb(c: &Coefficients, g: Grade) -> f64 {
    by_grade(g, [c.eta_jb_g1, c.eta_jb_g2, c.eta_jb_g3, c.eta_jb_g4])
}

/// Joint core shear capacity (N), simplified form
/// Vj ≤ (1/γRE)·k·ft·bj·hj (partial — the full §6.2.6 / Appendix D
/// expression also credits stirrups and axial force; not modelled).
pub fn joint_core_capacity(c: &Coefficients, ft_pa: f64, bj_m: f64, hj_m: f64) -> f64 {
    if c.gamma_re_shear > 0.0 {
        c.joint_core_k * ft_pa * bj_m * hj_m / c.gamma_re_shear
    } else {
        0.0
    }
}

// ── RC detailing limits ──────────────────────────────────────────────────

/// Stirrup detailing limits in the densified zone （加密区）.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StirrupLimits {
    /// Maximum spacing (mm) as a multiple of longitudinal bar diameter.
    pub spacing_d_mult: f64,
    /// Maximum spacing cap (mm).
    pub spacing_cap_mm: f64,
    /// Minimum stirrup diameter (mm).
    pub dia_min_mm: f64,
}

/// Column stirrup limits by grade (Table 6.3.7, partial).
pub fn column_stirrup_limits(g: Grade) -> StirrupLimits {
    match g {
        1 => StirrupLimits {
            spacing_d_mult: 6.0,
            spacing_cap_mm: 100.0,
            dia_min_mm: 10.0,
        },
        2 => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 100.0,
            dia_min_mm: 8.0,
        },
        3 => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 150.0,
            dia_min_mm: 8.0,
        },
        _ => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 150.0,
            dia_min_mm: 6.0,
        },
    }
}

/// Beam stirrup limits by grade (Table 6.3.2-2, partial); spacing also
/// limited to hb/4 (handled by the caller with the section depth).
pub fn beam_stirrup_limits(g: Grade) -> StirrupLimits {
    match g {
        1 => StirrupLimits {
            spacing_d_mult: 6.0,
            spacing_cap_mm: 100.0,
            dia_min_mm: 8.0,
        },
        2 => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 100.0,
            dia_min_mm: 8.0,
        },
        3 => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 150.0,
            dia_min_mm: 8.0,
        },
        _ => StirrupLimits {
            spacing_d_mult: 8.0,
            spacing_cap_mm: 150.0,
            dia_min_mm: 6.0,
        },
    }
}

/// Minimum stirrup volumetric ratio ρv,min = λv·fc/fyv with λv from the
/// axial compression ratio and grade (Table 6.3.9 simplified to a
/// linear ramp, partial).  Returns the ratio (dimensionless).
pub fn stirrup_volumetric_min(g: Grade, axial_ratio: f64, fc_mpa: f64, fyv_mpa: f64) -> f64 {
    // λv anchors at μN = 0.3 / 0.5 / 0.7 / 0.9 (partial simplification).
    let anchors: [f64; 4] = match g {
        1 => [0.12, 0.15, 0.18, 0.22],
        2 => [0.10, 0.13, 0.16, 0.20],
        3 => [0.09, 0.12, 0.15, 0.18],
        _ => [0.08, 0.10, 0.13, 0.16],
    };
    let mu = axial_ratio.clamp(0.3, 0.9);
    let t = (mu - 0.3) / 0.2;
    let idx = (t.floor() as usize).min(2);
    let frac = t - idx as f64;
    let lambda_v = anchors[idx] * (1.0 - frac) + anchors[idx + 1] * frac;
    if fyv_mpa > 0.0 {
        lambda_v * fc_mpa / fyv_mpa
    } else {
        f64::NAN
    }
}

/// Column longitudinal ratio minimum by grade (Table 6.3.7-1, partial);
/// `corner` adds the corner-column increment.
pub fn column_rho_min(c: &Coefficients, g: Grade, corner: bool) -> f64 {
    let base = by_grade(
        g,
        [
            c.col_rho_min_g1,
            c.col_rho_min_g2,
            c.col_rho_min_g3,
            c.col_rho_min_g4,
        ],
    );
    if corner {
        base + c.col_rho_min_corner_add
    } else {
        base
    }
}

/// Beam compression-zone height ratio limit ξ by grade (§6.3.3, partial).
pub fn beam_xi_limit(c: &Coefficients, g: Grade) -> f64 {
    if g <= 1 { c.beam_xi_g1 } else { c.beam_xi_g23 }
}

/// Whether a shear wall needs boundary elements （边缘构件） — flag only:
/// grade 1–3 walls at 7度 and above (partial simplification of §6.4.5).
pub fn wall_boundary_required(g: Grade, i: Intensity) -> bool {
    g <= 3 && i.degree() >= 7.0
}

// ── Steel seismic limits ─────────────────────────────────────────────────

/// Plate width–thickness limit k·√(235/fy) for a flange/web coefficient.
pub fn plate_limit(k: f64, fy_mpa: f64) -> f64 {
    if fy_mpa > 0.0 {
        k * (235.0 / fy_mpa).sqrt()
    } else {
        f64::NAN
    }
}

/// Steel beam flange / web and column flange coefficients by grade
/// (Table 8.3.2, partial).
pub fn steel_beam_flange_k(c: &Coefficients, g: Grade) -> f64 {
    by_grade(
        g,
        [
            c.steel_beam_flange_k_g1,
            c.steel_beam_flange_k_g2,
            c.steel_beam_flange_k_g3,
            c.steel_beam_flange_k_g4,
        ],
    )
}
pub fn steel_col_flange_k(c: &Coefficients, g: Grade) -> f64 {
    by_grade(
        g,
        [
            c.steel_col_flange_k_g1,
            c.steel_col_flange_k_g2,
            c.steel_col_flange_k_g3,
            c.steel_col_flange_k_g4,
        ],
    )
}
pub fn steel_beam_web_k(c: &Coefficients, g: Grade) -> f64 {
    by_grade(
        g,
        [
            c.steel_beam_web_k_g1,
            c.steel_beam_web_k_g2,
            c.steel_beam_web_k_g3,
            c.steel_beam_web_k_g4,
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b}");
    }

    #[test]
    fn alpha_max_and_tg_tables() {
        let c = Coefficients::default();
        close(alpha_max(&c, Intensity::I7, false), 0.08, 1e-12);
        close(alpha_max(&c, Intensity::I8_30, false), 0.24, 1e-12);
        close(alpha_max(&c, Intensity::I8, true), 0.90, 1e-12);
        close(alpha_max(&c, Intensity::I9, true), 1.40, 1e-12);
        // Site II, group 2 → 0.40 s; rare +0.05.
        close(tg(&c, SiteClass::II, 2, false), 0.40, 1e-12);
        close(tg(&c, SiteClass::II, 2, true), 0.45, 1e-12);
        close(tg(&c, SiteClass::IV, 3, false), 0.90, 1e-12);
        close(tg(&c, SiteClass::I0, 1, false), 0.20, 1e-12);
    }

    #[test]
    fn grade_determination() {
        let c = Coefficients::default();
        // Frame 7度 low-rise → grade 3; tall (>24 m) → 2; 8度 tall → 1.
        assert_eq!(seismic_grade(&c, System::Frame, Intensity::I7, 18.0), 3);
        assert_eq!(seismic_grade(&c, System::Frame, Intensity::I7, 30.0), 2);
        assert_eq!(seismic_grade(&c, System::Frame, Intensity::I8, 30.0), 1);
        assert_eq!(seismic_grade(&c, System::Frame, Intensity::I6, 18.0), 4);
        assert_eq!(seismic_grade(&c, System::Frame, Intensity::I9, 18.0), 1);
        // Frame-wall 7度 ≤60 m → 2.
        assert_eq!(seismic_grade(&c, System::FrameWall, Intensity::I7, 50.0), 2);
        assert_eq!(seismic_grade(&c, System::FrameWall, Intensity::I7, 70.0), 1);
    }

    #[test]
    fn drift_and_shear_coeff() {
        let c = Coefficients::default();
        close(drift_limit(&c, System::Frame, false), 1.0 / 550.0, 1e-12);
        close(drift_limit(&c, System::Wall, false), 1.0 / 1000.0, 1e-12);
        close(drift_limit(&c, System::Frame, true), 1.0 / 50.0, 1e-12);
        close(
            drift_limit(&c, System::SteelFrame, false),
            1.0 / 250.0,
            1e-12,
        );
        close(min_shear_coeff(&c, Intensity::I7, 1.0), 0.016, 1e-12);
        close(min_shear_coeff(&c, Intensity::I8_30, 1.0), 0.048, 1e-12);
        close(min_shear_coeff(&c, Intensity::I6, 1.0), 0.0, 1e-12);
        // Long period reduction 0.75×.
        close(min_shear_coeff(&c, Intensity::I8, 6.0), 0.032 * 0.75, 1e-12);
    }

    #[test]
    fn axial_ratio_and_limits() {
        let c = Coefficients::default();
        // N=3000 kN, fc=19.1 MPa (C40), A=0.6×0.6 → μN=3e6/(19.1e6·0.36)
        let mu = axial_ratio(3.0e6, 19.1e6, 0.36);
        close(mu, 3.0 / (19.1 * 0.36), 1e-9);
        close(mu, 0.4363, 1e-3);
        close(axial_ratio_limit(&c, 2, false, Intensity::I7), 0.75, 1e-12);
        close(axial_ratio_limit(&c, 1, true, Intensity::I9), 0.4, 1e-12);
        close(axial_ratio_limit(&c, 1, true, Intensity::I8), 0.5, 1e-12);
        close(axial_ratio_limit(&c, 3, true, Intensity::I8), 0.6, 1e-12);
    }

    #[test]
    fn capacity_design_factors() {
        let c = Coefficients::default();
        close(eta_c(&c, 1), 1.7, 1e-12);
        close(eta_c(&c, 3), 1.3, 1e-12);
        close(eta_vc(&c, 2), 1.3, 1e-12);
        close(eta_vb(&c, 1), 1.3, 1e-12);
        close(eta_jb(&c, 2), 1.2, 1e-12);
        // Joint core: k=1.1, ft=1.71 MPa, bj=hj=0.6 m, γRE=0.85
        // V = 1.1·1.71e6·0.36/0.85 = 796,659 N approx.
        let v = joint_core_capacity(&c, 1.71e6, 0.6, 0.6);
        close(v, 1.1 * 1.71e6 * 0.36 / 0.85, 1.0);
        close(v, 796_659.0, 1.0);
    }

    #[test]
    fn detailing_limits() {
        let c = Coefficients::default();
        let s = column_stirrup_limits(1);
        assert_eq!(s.spacing_cap_mm, 100.0);
        assert_eq!(s.dia_min_mm, 10.0);
        assert_eq!(beam_stirrup_limits(4).dia_min_mm, 6.0);
        // ρv,min grade 2, μN=0.5 → λv=0.13, fc=19.1, fyv=360
        let rv = stirrup_volumetric_min(2, 0.5, 19.1, 360.0);
        close(rv, 0.13 * 19.1 / 360.0, 1e-9);
        close(column_rho_min(&c, 2, false), 0.008, 1e-12);
        close(column_rho_min(&c, 2, true), 0.010, 1e-12);
        close(beam_xi_limit(&c, 1), 0.25, 1e-12);
        close(beam_xi_limit(&c, 2), 0.35, 1e-12);
        assert!(wall_boundary_required(2, Intensity::I7));
        assert!(!wall_boundary_required(4, Intensity::I7));
    }

    #[test]
    fn steel_limits() {
        let c = Coefficients::default();
        // Q355 beam flange grade 2: 10·√(235/355)=8.137
        close(
            plate_limit(steel_beam_flange_k(&c, 2), 355.0),
            10.0 * (235.0f64 / 355.0).sqrt(),
            1e-9,
        );
        close(plate_limit(10.0, 355.0), 8.137, 1e-3);
        close(steel_col_flange_k(&c, 1), 10.0, 1e-12);
        close(steel_beam_web_k(&c, 4), 85.0, 1e-12);
        close(damping(&c, System::SteelFrame, 8), 0.035, 1e-12);
        close(damping(&c, System::SteelFrame, 20), 0.02, 1e-12);
        close(damping(&c, System::Frame, 8), 0.05, 1e-12);
    }

    #[test]
    fn provenance_covers_defaults() {
        let prov = Coefficients::provenance();
        assert!(prov.len() >= 70, "{}", prov.len());
        assert!(prov.iter().all(|p| p.status == VerificationStatus::Partial));
        // Keys unique.
        let mut keys: Vec<_> = prov.iter().map(|p| p.key).collect();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), prov.len());
    }
}
