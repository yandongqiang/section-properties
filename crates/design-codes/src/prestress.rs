//! Prestressing: tendon geometry, JTG 3362-2018 §6.2 prestress losses and
//! equivalent nodal loads for the 3-D frame element.
//!
//! Pure functions only.  Units: tendon coordinates **m**, stresses **MPa**,
//! anchorage slip Δl **mm**, Ep **MPa**.  Tendon force P is whatever the
//! caller passes (e.g. σ·Ap in N with Ap in mm²); equivalent moments are
//! then P × m.
//!
//! Every code-derived constant is a field of a parameter struct whose
//! `Default` is the code value, with a `provenance()` table
//! ([`crate::time_dependent::ParamInfo`]).
//!
//! # Equivalent loads
//!
//! [`element_equivalent_nodal_loads`] returns the consistent 12-component
//! nodal load vector in **element local coordinates** with the frame3d DOF
//! ordering `[u_i, v_i, w_i, rx_i, ry_i, rz_i, u_j, …]` and frame3d sign
//! conventions (`θz = +dv/dx`, `θy = −dw/dx`) — the same object as
//! `structural_analysis::frame3d::FrameMemberLoad::equivalent_nodal_loads_local`.  It is
//! the action of the tendon on the concrete of one element with the tendon
//! cut at the element ends (anchor-like end forces included), so it is
//! self-equilibrated per element, the end terms cancel between neighbours,
//! and it can be used as the element fixed-end force vector for
//! member-end-force recovery.  It is computed by the virtual-work identity
//! `f_k = −∫ P(x)/s'(x) · r_p'(x)·δu_p,k'(x) dx` (integration by parts of
//! the distributed deviation/friction forces together with the anchor
//! terms), so only first derivatives of the tendon geometry are needed and
//! curvature, friction (varying P), eccentric anchors and kinks are all
//! included.

#![allow(clippy::too_many_arguments)]

use crate::time_dependent::{ParamInfo, VerificationStatus, interp1};

const SRC_622: &str = "JTG 3362-2018 §6.2.2 Eq.(6.2.2) + Table 6.2.2 (MoT English edition JTG 3362-2018(EN), xxgk.mot.gov.cn P020250113407723394396.pdf)";
const SRC_623: &str = "JTG 3362-2018 §6.2.3 Eq.(6.2.3) + Table 6.2.3";
const SRC_624: &str = "JTG 3362-2018 §6.2.4 Eq.(6.2.4)";
const SRC_625: &str = "JTG 3362-2018 §6.2.5 Eq.(6.2.5-1/2), Appendix H Eq.(H.0.1)";
const SRC_626: &str = "JTG 3362-2018 §6.2.6 Eq.(6.2.6-1..3)";
const SRC_C3: &str = "JTG 3362-2018 Appendix C, C.3.1 Table C.3.1";
const SRC_627: &str = "JTG 3362-2018 §6.2.7 Eq.(6.2.7-1..5)";
const SRC_614: &str = "JTG 3362-2018 §6.1.4 Eq.(6.1.4-1..3)";
const SRC_32: &str = "JTG 3362-2018 Tables 3.2.2-2, 3.2.3-2, 3.2.4";

// ---------------------------------------------------------------------------
// Material
// ---------------------------------------------------------------------------

/// Prestressing steel data and jacking-stress limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StrandProperties {
    /// Characteristic tensile strength fpk (MPa).
    pub fpk: f64,
    /// Design tensile strength fpd (MPa).
    pub fpd: f64,
    /// Elastic modulus Ep (MPa).
    pub ep: f64,
    /// σcon ≤ ratio·fpk, internal tendons (0.75).
    pub con_ratio_internal: f64,
    /// σcon ≤ ratio·fpk, external tendons (0.70).
    pub con_ratio_external: f64,
    /// σcon ≤ ratio·fpk, threaded bars (0.85).
    pub con_ratio_bar: f64,
    /// Allowance for overstressing / anchor-set compensation (+0.05·fpk).
    pub overstress_allowance: f64,
}

impl Default for StrandProperties {
    /// 1×7 strand, fpk = 1860 MPa.
    fn default() -> Self {
        Self {
            fpk: 1860.0,
            fpd: 1260.0,
            ep: 1.95e5,
            con_ratio_internal: 0.75,
            con_ratio_external: 0.70,
            con_ratio_bar: 0.85,
            overstress_allowance: 0.05,
        }
    }
}

impl StrandProperties {
    /// Provenance table.
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Self::default();
        let v = VerificationStatus::Verified;
        vec![
            ParamInfo {
                key: "fpk",
                label: "fpk 钢绞线 1860 级",
                unit: "MPa",
                default: d.fpk,
                status: v,
                source: SRC_32,
            },
            ParamInfo {
                key: "fpd",
                label: "fpd",
                unit: "MPa",
                default: d.fpd,
                status: v,
                source: SRC_32,
            },
            ParamInfo {
                key: "ep",
                label: "Ep 钢绞线",
                unit: "MPa",
                default: d.ep,
                status: v,
                source: SRC_32,
            },
            ParamInfo {
                key: "con_ratio_internal",
                label: "体内束 σcon≤0.75fpk",
                unit: "",
                default: d.con_ratio_internal,
                status: v,
                source: SRC_614,
            },
            ParamInfo {
                key: "con_ratio_external",
                label: "体外束 σcon≤0.70fpk",
                unit: "",
                default: d.con_ratio_external,
                status: v,
                source: SRC_614,
            },
            ParamInfo {
                key: "con_ratio_bar",
                label: "螺纹钢筋 σcon≤0.85fpk",
                unit: "",
                default: d.con_ratio_bar,
                status: v,
                source: SRC_614,
            },
            ParamInfo {
                key: "overstress_allowance",
                label: "超张拉/补偿锚口损失可加 0.05fpk",
                unit: "",
                default: d.overstress_allowance,
                status: v,
                source: SRC_614,
            },
        ]
    }

    /// Maximum jacking stress (MPa) for a strand/wire tendon.
    pub fn sigma_con_limit(&self, external: bool, overstress: bool) -> f64 {
        let r = if external {
            self.con_ratio_external
        } else {
            self.con_ratio_internal
        };
        let extra = if overstress {
            self.overstress_allowance
        } else {
            0.0
        };
        (r + extra) * self.fpk
    }
}

// ---------------------------------------------------------------------------
// Friction coefficients (Table 6.2.2) and anchorage slip (Table 6.2.3)
// ---------------------------------------------------------------------------

/// Duct type of Table 6.2.2.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DuctType {
    /// Embedded corrugated metal duct (预埋金属波纹管).
    #[default]
    CorrugatedMetal,
    /// Embedded corrugated plastic duct (预埋塑料波纹管).
    CorrugatedPlastic,
    /// Embedded iron-sheet duct (预埋铁皮管).
    IronSheet,
    /// Embedded steel duct (预埋钢管).
    SteelPipe,
    /// Formed with removable cores (抽芯成型).
    RemovableCore,
    /// External tendon in steel tube (体外束 钢管).
    ExternalSteelTube,
    /// External tendon in HDPE duct (体外束 高密度聚乙烯管).
    ExternalHdpe,
}

impl DuctType {
    /// All duct types, in table order.
    pub const ALL: [DuctType; 7] = [
        DuctType::CorrugatedMetal,
        DuctType::CorrugatedPlastic,
        DuctType::IronSheet,
        DuctType::SteelPipe,
        DuctType::RemovableCore,
        DuctType::ExternalSteelTube,
        DuctType::ExternalHdpe,
    ];
    fn idx(self) -> usize {
        DuctType::ALL.iter().position(|d| *d == self).unwrap_or(0)
    }
}

/// One row of Table 6.2.2.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DuctFrictionRow {
    /// Wobble coefficient k (1/m).
    pub k: f64,
    /// μ range for strand / wire bundle.
    pub mu_strand: [f64; 2],
    /// μ range for unbonded strand (external tendons only; NaN otherwise).
    pub mu_unbonded: [f64; 2],
    /// μ for threaded bar (NaN = not applicable).
    pub mu_bar: f64,
}

/// Which value to take from a μ range.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RangePick {
    /// Lower bound.
    Lower,
    /// Mid value.
    Mid,
    /// Upper bound (conservative for friction loss).
    #[default]
    Upper,
}

/// Table 6.2.2 (all rows editable).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DuctFrictionTable {
    /// Rows in [`DuctType::ALL`] order.
    pub rows: [DuctFrictionRow; 7],
}

impl Default for DuctFrictionTable {
    fn default() -> Self {
        let n = f64::NAN;
        Self {
            rows: [
                DuctFrictionRow {
                    k: 0.0015,
                    mu_strand: [0.20, 0.25],
                    mu_unbonded: [n, n],
                    mu_bar: 0.50,
                },
                DuctFrictionRow {
                    k: 0.0015,
                    mu_strand: [0.15, 0.20],
                    mu_unbonded: [n, n],
                    mu_bar: n,
                },
                DuctFrictionRow {
                    k: 0.0030,
                    mu_strand: [0.35, 0.35],
                    mu_unbonded: [n, n],
                    mu_bar: 0.40,
                },
                DuctFrictionRow {
                    k: 0.0010,
                    mu_strand: [0.25, 0.25],
                    mu_unbonded: [n, n],
                    mu_bar: n,
                },
                DuctFrictionRow {
                    k: 0.0015,
                    mu_strand: [0.55, 0.55],
                    mu_unbonded: [n, n],
                    mu_bar: 0.60,
                },
                DuctFrictionRow {
                    k: 0.0,
                    mu_strand: [0.20, 0.25],
                    mu_unbonded: [0.08, 0.10],
                    mu_bar: n,
                },
                DuctFrictionRow {
                    k: 0.0,
                    mu_strand: [0.12, 0.15],
                    mu_unbonded: [0.08, 0.10],
                    mu_bar: n,
                },
            ],
        }
    }
}

/// Friction coefficients (μ, k) actually used.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrictionCoefficients {
    /// μ (1/rad).
    pub mu: f64,
    /// k (1/m).
    pub k: f64,
}

impl DuctFrictionTable {
    /// Provenance (whole table verified against the MoT English edition).
    pub fn provenance() -> Vec<ParamInfo> {
        vec![ParamInfo {
            key: "rows",
            label: "表6.2.2 k, μ（金属波纹管 0.0015/0.20~0.25/螺纹钢 0.50；塑料波纹管 0.0015/0.15~0.20；铁皮管 0.0030/0.35/0.40；钢管 0.0010/0.25；抽芯 0.0015/0.55/0.60；体外钢管 0/0.20~0.25(无粘结 0.08~0.10)；体外HDPE 0/0.12~0.15(0.08~0.10)）",
            unit: "",
            default: 0.25,
            status: VerificationStatus::Verified,
            source: SRC_622,
        }]
    }

    /// (μ, k) for a duct, strand (`bar = false`) or threaded bar, picking
    /// from the μ range; `unbonded` selects the parenthesised external value.
    pub fn coefficients(
        &self,
        duct: DuctType,
        bar: bool,
        unbonded: bool,
        pick: RangePick,
    ) -> FrictionCoefficients {
        let r = self.rows[duct.idx()];
        let rng = if bar {
            [r.mu_bar, r.mu_bar]
        } else if unbonded && r.mu_unbonded[0].is_finite() {
            r.mu_unbonded
        } else {
            r.mu_strand
        };
        let mu = match pick {
            RangePick::Lower => rng[0],
            RangePick::Mid => 0.5 * (rng[0] + rng[1]),
            RangePick::Upper => rng[1],
        };
        FrictionCoefficients { mu, k: r.k }
    }
}

/// Anchorage / joint type of Table 6.2.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AnchorType {
    /// Steel conical anchorage for wire bundle (钢丝束钢制锥形锚具) 6 mm.
    SteelCone,
    /// Wedge (clip) anchorage with top pressure (夹片式 有顶压) 4 mm.
    WedgeWithPressure,
    /// Wedge anchorage without top pressure (夹片式 无顶压) 6 mm.
    #[default]
    WedgeWithoutPressure,
    /// Button-head anchorage (镦头锚具) 1 mm.
    ButtonHead,
    /// Gap of each added pad (每块后加垫板的缝隙) 2 mm.
    AddedPad,
    /// Gap of nut (螺母缝隙) 1–3 mm.
    NutGap,
    /// Cement-mortar joint (水泥砂浆接缝) 1 mm.
    CementJoint,
    /// Epoxy-mortar joint (环氧树脂砂浆接缝) 1 mm.
    EpoxyJoint,
}

/// Table 6.2.3 slip values Δl (mm), editable.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnchorSlipTable {
    /// Steel cone.
    pub steel_cone: f64,
    /// Wedge with top pressure.
    pub wedge_with_pressure: f64,
    /// Wedge without top pressure.
    pub wedge_without_pressure: f64,
    /// Button-head.
    pub button_head: f64,
    /// Each added pad.
    pub added_pad: f64,
    /// Nut gap (table: 1–3; note: 2–3 for one-time jacking, 1 if jacked
    /// twice; default 2).
    pub nut_gap: f64,
    /// Cement-mortar joint.
    pub cement_joint: f64,
    /// Epoxy joint.
    pub epoxy_joint: f64,
}

impl Default for AnchorSlipTable {
    fn default() -> Self {
        Self {
            steel_cone: 6.0,
            wedge_with_pressure: 4.0,
            wedge_without_pressure: 6.0,
            button_head: 1.0,
            added_pad: 2.0,
            nut_gap: 2.0,
            cement_joint: 1.0,
            epoxy_joint: 1.0,
        }
    }
}

impl AnchorSlipTable {
    /// Provenance.
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Self::default();
        vec![
            ParamInfo {
                key: "steel_cone",
                label: "钢丝束钢制锥形锚具",
                unit: "mm",
                default: d.steel_cone,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "wedge_with_pressure",
                label: "夹片式锚具 有顶压",
                unit: "mm",
                default: d.wedge_with_pressure,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "wedge_without_pressure",
                label: "夹片式锚具 无顶压",
                unit: "mm",
                default: d.wedge_without_pressure,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "button_head",
                label: "带螺帽锚具的螺帽缝隙/镦头锚具",
                unit: "mm",
                default: d.button_head,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "added_pad",
                label: "每块后加垫板的缝隙",
                unit: "mm",
                default: d.added_pad,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "nut_gap",
                label: "螺母缝隙 1~3（取 2）",
                unit: "mm",
                default: d.nut_gap,
                status: Partial,
                source: SRC_623,
            },
            ParamInfo {
                key: "cement_joint",
                label: "水泥砂浆接缝",
                unit: "mm",
                default: d.cement_joint,
                status: Verified,
                source: SRC_623,
            },
            ParamInfo {
                key: "epoxy_joint",
                label: "环氧树脂砂浆接缝",
                unit: "mm",
                default: d.epoxy_joint,
                status: Verified,
                source: SRC_623,
            },
        ]
    }

    /// Δl (mm) of one anchorage / joint type.
    pub fn slip(&self, a: AnchorType) -> f64 {
        match a {
            AnchorType::SteelCone => self.steel_cone,
            AnchorType::WedgeWithPressure => self.wedge_with_pressure,
            AnchorType::WedgeWithoutPressure => self.wedge_without_pressure,
            AnchorType::ButtonHead => self.button_head,
            AnchorType::AddedPad => self.added_pad,
            AnchorType::NutGap => self.nut_gap,
            AnchorType::CementJoint => self.cement_joint,
            AnchorType::EpoxyJoint => self.epoxy_joint,
        }
    }
}

// ---------------------------------------------------------------------------
// Basic loss formulas
// ---------------------------------------------------------------------------

/// σl1 = σcon·[1 − e^−(μθ + kx)] (Eq. 6.2.2); θ rad, x m.
pub fn friction_loss(sigma_con: f64, mu: f64, theta: f64, k: f64, x: f64) -> f64 {
    sigma_con * (1.0 - (-(mu * theta + k * x)).exp())
}

/// σl2 = ΣΔl·Ep / l for straight tendons (Eq. 6.2.3); Δl mm, l mm.
pub fn anchorage_loss_straight(sum_slip_mm: f64, ep: f64, l_mm: f64) -> f64 {
    sum_slip_mm * ep / l_mm
}

/// Appendix G closed form for one jacking end.  Inputs: σcon, σ after
/// friction at distance `l_m` (m) from the anchor (G.0.1: Δσd = (σ0 − σl)/l),
/// ΣΔl (mm), Ep.  Returns (lf in m, Δσ at the anchor in MPa).  For lf > l
/// the trapezoid rule of G.0.1 gives Δσ' (returned as the anchor loss).
pub fn appendix_g_anchor_set(
    sigma_con: f64,
    sigma_l: f64,
    l_m: f64,
    sum_slip_mm: f64,
    ep: f64,
) -> (f64, f64) {
    let l = l_m * 1000.0;
    let dsd = (sigma_con - sigma_l) / l;
    let area = sum_slip_mm * ep;
    let lf = (area / dsd).sqrt();
    if lf <= l {
        (lf / 1000.0, 2.0 * dsd * lf)
    } else {
        (lf / 1000.0, (area + dsd * l * l) / l)
    }
}

/// σl3 = c·(t2 − t1) (Eq. 6.2.4, c = 2 MPa/°C).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureLossParams {
    /// Coefficient c (2.0 MPa/°C).
    pub coef: f64,
}
impl Default for TemperatureLossParams {
    fn default() -> Self {
        Self { coef: 2.0 }
    }
}
impl TemperatureLossParams {
    /// σl3 (MPa).
    pub fn loss(&self, t2: f64, t1: f64) -> f64 {
        self.coef * (t2 - t1)
    }
    /// Provenance.
    pub fn provenance() -> Vec<ParamInfo> {
        vec![ParamInfo {
            key: "coef",
            label: "σl3 = 2(t2−t1)",
            unit: "MPa/°C",
            default: 2.0,
            status: VerificationStatus::Verified,
            source: SRC_624,
        }]
    }
}

/// Elastic-shortening parameters (§6.2.5 / Appendix H).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElasticShorteningParams {
    /// Divisor c in (m − 1)/c of Eq. (H.0.1): 2.
    pub h_divisor: f64,
}
impl Default for ElasticShorteningParams {
    fn default() -> Self {
        Self { h_divisor: 2.0 }
    }
}
impl ElasticShorteningParams {
    /// Provenance.
    pub fn provenance() -> Vec<ParamInfo> {
        vec![ParamInfo {
            key: "h_divisor",
            label: "σl4=(m−1)/2·αEp·Δσpc 中的 2",
            unit: "",
            default: 2.0,
            status: VerificationStatus::Verified,
            source: SRC_625,
        }]
    }
    /// Post-tensioning, exact sum (Eq. 6.2.5-1): αEp·ΣΔσpc (stresses at the
    /// tendon centroid caused by the batches tensioned later).
    pub fn post_tension_sum(&self, alpha_ep: f64, delta_sigma_pc: &[f64]) -> f64 {
        alpha_ep * delta_sigma_pc.iter().sum::<f64>()
    }
    /// Post-tensioning simplified (Eq. H.0.1): (m − 1)/2 · αEp · Δσpc, with
    /// Δσpc the stress from ONE batch at the centroid of all tendons
    /// (average loss of the m batches).
    pub fn post_tension_simplified(&self, alpha_ep: f64, m: usize, delta_sigma_pc_one: f64) -> f64 {
        (m.max(1) as f64 - 1.0) / self.h_divisor * alpha_ep * delta_sigma_pc_one
    }
    /// Loss of the i-th (1-based) of m equal batches: (m − i)·αEp·Δσpc.
    pub fn post_tension_ith(
        &self,
        alpha_ep: f64,
        m: usize,
        i: usize,
        delta_sigma_pc_one: f64,
    ) -> f64 {
        (m as f64 - i as f64).max(0.0) * alpha_ep * delta_sigma_pc_one
    }
    /// Pretensioning (Eq. 6.2.5-2): αEp·σpc.
    pub fn pretension(&self, alpha_ep: f64, sigma_pc: f64) -> f64 {
        alpha_ep * sigma_pc
    }
}

/// Jacking procedure (ψ in Eq. 6.2.6-1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JackingProcedure {
    /// One-time jacking (ψ = 1.0).
    #[default]
    OneTime,
    /// Overstress jacking (ψ = 0.9).
    Overstress,
}

/// Relaxation class (ζ).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RelaxationClass {
    /// Class I, normal relaxation (ζ = 1.0).
    Normal,
    /// Class II, low relaxation (ζ = 0.3).
    #[default]
    Low,
}

/// Relaxation parameters (§6.2.6 + Table C.3.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelaxationParams {
    /// ψ one-time.
    pub psi_one_time: f64,
    /// ψ overstress.
    pub psi_overstress: f64,
    /// ζ class I.
    pub zeta_normal: f64,
    /// ζ class II.
    pub zeta_low: f64,
    /// 0.52 in (0.52·σpe/fpk − 0.26).
    pub a: f64,
    /// 0.26.
    pub b: f64,
    /// Threaded bar one-time: 0.05σcon.
    pub bar_one_time: f64,
    /// Threaded bar overstress: 0.035σcon.
    pub bar_overstress: f64,
    /// Table C.3.1 times (d).
    pub time_axis: [f64; 5],
    /// Table C.3.1 ratios.
    pub time_ratio: [f64; 5],
}

impl Default for RelaxationParams {
    fn default() -> Self {
        Self {
            psi_one_time: 1.0,
            psi_overstress: 0.9,
            zeta_normal: 1.0,
            zeta_low: 0.3,
            a: 0.52,
            b: 0.26,
            bar_one_time: 0.05,
            bar_overstress: 0.035,
            time_axis: [2.0, 10.0, 20.0, 30.0, 40.0],
            time_ratio: [0.50, 0.61, 0.74, 0.87, 1.00],
        }
    }
}

impl RelaxationParams {
    /// Provenance.
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        let d = Self::default();
        vec![
            ParamInfo {
                key: "psi_one_time",
                label: "ψ 一次张拉",
                unit: "",
                default: d.psi_one_time,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "psi_overstress",
                label: "ψ 超张拉",
                unit: "",
                default: d.psi_overstress,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "zeta_normal",
                label: "ζ Ⅰ级松弛",
                unit: "",
                default: d.zeta_normal,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "zeta_low",
                label: "ζ Ⅱ级松弛(低松弛)",
                unit: "",
                default: d.zeta_low,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "a",
                label: "0.52",
                unit: "",
                default: d.a,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "b",
                label: "0.26",
                unit: "",
                default: d.b,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "bar_one_time",
                label: "螺纹钢筋 一次张拉 0.05σcon",
                unit: "",
                default: d.bar_one_time,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "bar_overstress",
                label: "螺纹钢筋 超张拉 0.035σcon",
                unit: "",
                default: d.bar_overstress,
                status: Verified,
                source: SRC_626,
            },
            ParamInfo {
                key: "time_ratio",
                label: "表C.3.1 中间值/终值 2/10/20/30/40 d",
                unit: "",
                default: d.time_ratio[0],
                status: Verified,
                source: SRC_C3,
            },
            ParamInfo {
                key: "time_ratio(t<2d)",
                label: "t<2 d 由 0 线性插值至 0.50（规范未给）",
                unit: "",
                default: 0.0,
                status: Partial,
                source: "extension, not in the code",
            },
        ]
    }

    /// Ultimate relaxation loss of wire/strand (Eq. 6.2.6-1), clamped ≥ 0
    /// (zero for σpe/fpk ≤ b/a = 0.5, per the commentary).
    pub fn strand_loss(
        &self,
        sigma_pe: f64,
        fpk: f64,
        procedure: JackingProcedure,
        class: RelaxationClass,
    ) -> f64 {
        let psi = match procedure {
            JackingProcedure::OneTime => self.psi_one_time,
            JackingProcedure::Overstress => self.psi_overstress,
        };
        let zeta = match class {
            RelaxationClass::Normal => self.zeta_normal,
            RelaxationClass::Low => self.zeta_low,
        };
        (psi * zeta * (self.a * sigma_pe / fpk - self.b) * sigma_pe).max(0.0)
    }

    /// Threaded-bar relaxation loss (Eq. 6.2.6-2/3).
    pub fn bar_loss(&self, sigma_con: f64, procedure: JackingProcedure) -> f64 {
        match procedure {
            JackingProcedure::OneTime => self.bar_one_time * sigma_con,
            JackingProcedure::Overstress => self.bar_overstress * sigma_con,
        }
    }

    /// Ratio of intermediate to ultimate relaxation loss at `days` after
    /// anchoring (Table C.3.1, linear interpolation; 0 → 0.5 over 0–2 d;
    /// 1.0 beyond 40 d).
    pub fn time_ratio_at(&self, days: f64) -> f64 {
        if days <= 0.0 {
            return 0.0;
        }
        let mut ax = [0.0; 6];
        let mut v = [0.0; 6];
        ax[1..].copy_from_slice(&self.time_axis);
        v[1..].copy_from_slice(&self.time_ratio);
        interp1(&ax, &v, days)
    }
}

/// Creep & shrinkage loss parameters (§6.2.7).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CreepShrinkageLossParams {
    /// 0.9 numerator factor.
    pub factor: f64,
    /// 15 in 1 + 15ρρps.
    pub rho_factor: f64,
    /// σpc ≤ ratio·f'cu (0.5).
    pub sigma_pc_limit_ratio: f64,
}
impl Default for CreepShrinkageLossParams {
    fn default() -> Self {
        Self {
            factor: 0.9,
            rho_factor: 15.0,
            sigma_pc_limit_ratio: 0.5,
        }
    }
}

impl CreepShrinkageLossParams {
    /// Provenance.
    pub fn provenance() -> Vec<ParamInfo> {
        use VerificationStatus::*;
        vec![
            ParamInfo {
                key: "factor",
                label: "0.9",
                unit: "",
                default: 0.9,
                status: Verified,
                source: SRC_627,
            },
            ParamInfo {
                key: "rho_factor",
                label: "1+15ρρps 的 15",
                unit: "",
                default: 15.0,
                status: Verified,
                source: SRC_627,
            },
            ParamInfo {
                key: "sigma_pc_limit_ratio",
                label: "σpc ≤ 0.5f'cu",
                unit: "",
                default: 0.5,
                status: Verified,
                source: SRC_627,
            },
        ]
    }

    /// σl6(t) (Eq. 6.2.7-1).  `sigma_pc` compression positive (MPa); clamped
    /// to [0, 0.5·f'cu] when `fcu_prime > 0` (tension → 0).
    pub fn loss(
        &self,
        ep: f64,
        eps_cs: f64,
        alpha_ep: f64,
        sigma_pc: f64,
        phi: f64,
        rho: f64,
        rho_ps: f64,
        fcu_prime: f64,
    ) -> f64 {
        let mut s = sigma_pc.max(0.0);
        if fcu_prime > 0.0 {
            s = s.min(self.sigma_pc_limit_ratio * fcu_prime);
        }
        self.factor * (ep * eps_cs + alpha_ep * s * phi) / (1.0 + self.rho_factor * rho * rho_ps)
    }
}

/// ρ = (Ap + As)/A and ρps = 1 + eps²/i², eps = (Ap·ep + As·es)/(Ap + As),
/// i² = I/A (Eq. 6.2.7-3..5; use A0/I0 for pretension, An/In for
/// post-tension).  Returns (ρ, ρps).
pub fn reinforcement_ratios(
    ap: f64,
    a_s: f64,
    ep_ecc: f64,
    es_ecc: f64,
    area: f64,
    inertia: f64,
) -> (f64, f64) {
    let rho = (ap + a_s) / area;
    let eps = if ap + a_s > 0.0 {
        (ap * ep_ecc + a_s * es_ecc) / (ap + a_s)
    } else {
        0.0
    };
    let i2 = inertia / area;
    (rho, 1.0 + eps * eps / i2)
}

/// Loss groups of Table 6.2.8 for a post-tensioned member:
/// σlI = σl1 + σl2 + σl4, σlII = σl5 + σl6.
pub fn post_tension_loss_groups(l1: f64, l2: f64, l4: f64, l5: f64, l6: f64) -> (f64, f64) {
    (l1 + l2 + l4, l5 + l6)
}

/// Loss groups of Table 6.2.8 for a pretensioned member:
/// σlI = σl2 + σl3 + σl4 + 0.5σl5, σlII = 0.5σl5 + σl6.
pub fn pretension_loss_groups(l2: f64, l3: f64, l4: f64, l5: f64, l6: f64) -> (f64, f64) {
    (l2 + l3 + l4 + 0.5 * l5, 0.5 * l5 + l6)
}

// ---------------------------------------------------------------------------
// Tendon geometry
// ---------------------------------------------------------------------------

/// Quadratic tendon segment in chain coordinates:
/// y(x) = y[0] + y[1]·ξ + y[2]·ξ², z likewise, ξ = x − x0 (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadSegment {
    /// Start x (m).
    pub x0: f64,
    /// End x (m).
    pub x1: f64,
    /// y coefficients.
    pub y: [f64; 3],
    /// z coefficients.
    pub z: [f64; 3],
}

impl QuadSegment {
    /// Straight segment between (x0,y0,z0) and (x1,y1,z1).
    pub fn line(x0: f64, y0: f64, z0: f64, x1: f64, y1: f64, z1: f64) -> Self {
        let l = x1 - x0;
        Self {
            x0,
            x1,
            y: [y0, (y1 - y0) / l, 0.0],
            z: [z0, (z1 - z0) / l, 0.0],
        }
    }

    /// Parabola in y through three points (z constant `z0`).
    pub fn parabola_3pt(x0: f64, y0: f64, xm: f64, ym: f64, x1: f64, y1: f64, z0: f64) -> Self {
        let (s1, s2) = (xm - x0, x1 - x0);
        let (d1, d2) = (ym - y0, y1 - y0);
        let c = (d2 / s2 - d1 / s1) / (s2 - s1);
        let b = d1 / s1 - c * s1;
        Self {
            x0,
            x1,
            y: [y0, b, c],
            z: [z0, 0.0, 0.0],
        }
    }

    /// Parabola in y from (x0,y0) to a vertex (zero slope) at (x1,y1).
    pub fn parabola_to_vertex(x0: f64, y0: f64, x1: f64, y1: f64, z0: f64) -> Self {
        let l = x1 - x0;
        let c = (y0 - y1) / (l * l);
        Self {
            x0,
            x1,
            y: [y0, -2.0 * c * l, c],
            z: [z0, 0.0, 0.0],
        }
    }

    /// Parabola in y from a vertex at (x0,y0) to (x1,y1).
    pub fn parabola_from_vertex(x0: f64, y0: f64, x1: f64, y1: f64, z0: f64) -> Self {
        let l = x1 - x0;
        Self {
            x0,
            x1,
            y: [y0, 0.0, (y1 - y0) / (l * l)],
            z: [z0, 0.0, 0.0],
        }
    }

    /// [y, z, y', z'] at x.
    pub fn eval(&self, x: f64) -> [f64; 4] {
        let s = x - self.x0;
        [
            self.y[0] + self.y[1] * s + self.y[2] * s * s,
            self.z[0] + self.z[1] * s + self.z[2] * s * s,
            self.y[1] + 2.0 * self.y[2] * s,
            self.z[1] + 2.0 * self.z[2] * s,
        ]
    }
}

/// How the angular change θ is accumulated for a spatial tendon.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AngleRule {
    /// Exact spatial angle ∫|dt/ds|ds (+ kinks).
    #[default]
    Spatial,
    /// √(θv² + θh²) of the projected angle sums (common design-office
    /// approximation, not stated in JTG 3362 — Unverified).
    SrssProjections,
}

/// How the duct length x in kx is measured.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LengthRule {
    /// True arc length.
    #[default]
    ArcLength,
    /// Projection on the member axis (allowed by §6.2.2).
    Projected,
}

/// Tendon profile in chain coordinates (x along the member chain axis;
/// y, z = offsets from the centroid along element local y / z, m).
#[derive(Debug, Clone, PartialEq)]
pub struct TendonProfile {
    /// Contiguous segments, ascending x.
    pub segments: Vec<QuadSegment>,
}

/// One evaluated tendon point (chain coordinates).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TendonPoint {
    /// y offset (m).
    pub y: f64,
    /// z offset (m).
    pub z: f64,
    /// dy/dx.
    pub dy: f64,
    /// dz/dx.
    pub dz: f64,
}

fn tangent_angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    let c = cross(a, b);
    norm(c).atan2(dot(a, b))
}

impl TendonProfile {
    /// From segments (must be contiguous, ascending).
    pub fn new(segments: Vec<QuadSegment>) -> Self {
        Self { segments }
    }

    /// Straight polyline through points (x, y, z).
    pub fn polyline(points: &[(f64, f64, f64)]) -> Self {
        let segs = points
            .windows(2)
            .map(|w| QuadSegment::line(w[0].0, w[0].1, w[0].2, w[1].0, w[1].1, w[1].2))
            .collect();
        Self { segments: segs }
    }

    /// Symmetric parabola over [0, L]: y = e_end at both ends, e_mid at L/2.
    pub fn symmetric_parabola(l: f64, e_end: f64, e_mid: f64) -> Self {
        Self {
            segments: vec![QuadSegment::parabola_3pt(
                0.0,
                e_end,
                0.5 * l,
                e_mid,
                l,
                e_end,
                0.0,
            )],
        }
    }

    /// Start x.
    pub fn x_start(&self) -> f64 {
        self.segments.first().map_or(0.0, |s| s.x0)
    }
    /// End x.
    pub fn x_end(&self) -> f64 {
        self.segments.last().map_or(0.0, |s| s.x1)
    }

    fn seg_index(&self, x: f64) -> usize {
        for (i, s) in self.segments.iter().enumerate() {
            if x < s.x1 {
                return i;
            }
        }
        self.segments.len().saturating_sub(1)
    }

    /// Evaluate at x (right-continuous at segment joints).
    pub fn eval(&self, x: f64) -> TendonPoint {
        let v = self.segments[self.seg_index(x)].eval(x);
        TendonPoint {
            y: v[0],
            z: v[1],
            dy: v[2],
            dz: v[3],
        }
    }

    /// Cumulative (θ, length) from the profile start at ascending stations.
    /// A kink at a station is counted as already passed.
    pub fn cumulative_angle_length(
        &self,
        stations: &[f64],
        angle: AngleRule,
        length: LengthRule,
    ) -> Vec<(f64, f64)> {
        const N: usize = 64;
        // Piece list: (xa, xb, segment).
        let mut out = Vec::with_capacity(stations.len());
        let x0 = self.x_start();
        // Precompute per-segment fine grid and accumulate.
        let mut grid: Vec<(f64, f64, f64, f64)> = vec![(x0, 0.0, 0.0, 0.0)]; // x, θ, θsrss, s
        let (mut th, mut thy, mut thz, mut len) = (0.0, 0.0, 0.0, 0.0);
        let mut prev_t: Option<[f64; 3]> = None;
        for seg in &self.segments {
            let t_start = {
                let v = seg.eval(seg.x0);
                [1.0, v[2], v[3]]
            };
            if let Some(pt) = prev_t {
                th += tangent_angle(pt, t_start);
                thy += (pt[1].atan() - t_start[1].atan()).abs();
                thz += (pt[2].atan() - t_start[2].atan()).abs();
                grid.push((seg.x0, th, (thy * thy + thz * thz).sqrt(), len));
            }
            let mut xs: Vec<f64> = (0..=N)
                .map(|k| seg.x0 + (seg.x1 - seg.x0) * k as f64 / N as f64)
                .collect();
            for &x in stations {
                if x > seg.x0 && x < seg.x1 {
                    xs.push(x);
                }
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
            for w in xs.windows(2) {
                let (xa, xb) = (w[0], w[1]);
                if xb <= xa {
                    continue;
                }
                let va = seg.eval(xa);
                let vb = seg.eval(xb);
                th += tangent_angle([1.0, va[2], va[3]], [1.0, vb[2], vb[3]]);
                thy += (va[2].atan() - vb[2].atan()).abs();
                thz += (va[3].atan() - vb[3].atan()).abs();
                let f = |x: f64| {
                    let v = seg.eval(x);
                    (1.0 + v[2] * v[2] + v[3] * v[3]).sqrt()
                };
                len += (xb - xa) / 6.0 * (f(xa) + 4.0 * f(0.5 * (xa + xb)) + f(xb));
                grid.push((xb, th, (thy * thy + thz * thz).sqrt(), len));
            }
            let v = seg.eval(seg.x1);
            prev_t = Some([1.0, v[2], v[3]]);
        }
        for &x in stations {
            // Last grid entry with gx <= x (so kinks at x are included).
            let mut e = grid[0];
            for g in &grid {
                if g.0 <= x + 1e-12 {
                    e = *g;
                } else {
                    break;
                }
            }
            let t = match angle {
                AngleRule::Spatial => e.1,
                AngleRule::SrssProjections => e.2,
            };
            let l = match length {
                LengthRule::ArcLength => e.3,
                LengthRule::Projected => x - x0,
            };
            out.push((t, l));
        }
        out
    }
}

/// Cumulative angle change and arc length along a 3-D polyline (e.g. a
/// tendon sampled in global coordinates).  Returns (θ_i, s_i) per point.
pub fn polyline_angle_length(points: &[[f64; 3]]) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(points.len());
    if points.is_empty() {
        return out;
    }
    out.push((0.0, 0.0));
    let (mut th, mut s) = (0.0, 0.0);
    for i in 1..points.len() {
        let d = sub(points[i], points[i - 1]);
        s += norm(d);
        if i >= 2 {
            th += tangent_angle(sub(points[i - 1], points[i - 2]), d);
        }
        out.push((th, s));
    }
    out
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// Uniform equivalent load of a parabolic tendon with sag `e` over `l`:
/// w = 8Pe/L².
pub fn parabolic_equivalent_load(p: f64, e: f64, l: f64) -> f64 {
    8.0 * p * e / (l * l)
}

// ---------------------------------------------------------------------------
// Instantaneous losses along a tendon
// ---------------------------------------------------------------------------

/// Which end(s) are jacked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JackingEnds {
    /// Jack at the profile start.
    #[default]
    Start,
    /// Jack at the profile end.
    End,
    /// Jack at both ends (each end computed separately; at each section the
    /// larger remaining stress governs — interpretation of G.0.3, Partial).
    Both,
}

/// Anchorage-set (reverse friction) method.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AnchorSetMethod {
    /// Mirror of the actual friction curve, σa = 2σf(lf) − σf(s) (reverse
    /// friction = forward friction, G.0.1/G.0.2 applied to the real friction
    /// curve), area ∫(σf − σa)ds = ΣΔl·Ep.
    #[default]
    MirrorNumerical,
    /// Appendix G closed form: uniform Δσd = (σcon − σl)/l over the whole
    /// tendon, lf = √(ΣΔl·Ep/Δσd), Δσ = 2Δσd·lf, trapezoid when lf > l.
    AppendixG,
    /// Exponential reverse friction σa = σf(lf)²/σf(s).
    ExponentialNumerical,
}

/// Input for [`tendon_instant_losses`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TendonLossInput {
    /// Jacking stress σcon (MPa).
    pub sigma_con: f64,
    /// Friction coefficients.
    pub friction: FrictionCoefficients,
    /// ΣΔl at the start anchorage (mm).
    pub slip_start_mm: f64,
    /// ΣΔl at the end anchorage (mm).
    pub slip_end_mm: f64,
    /// Ep (MPa).
    pub ep: f64,
    /// Jacked ends.
    pub jacking: JackingEnds,
    /// Anchor-set method.
    pub anchor_method: AnchorSetMethod,
    /// Angle rule.
    pub angle_rule: AngleRule,
    /// Length rule.
    pub length_rule: LengthRule,
}

impl Default for TendonLossInput {
    fn default() -> Self {
        let s = StrandProperties::default();
        Self {
            sigma_con: s.con_ratio_internal * s.fpk,
            friction: FrictionCoefficients {
                mu: 0.25,
                k: 0.0015,
            },
            slip_start_mm: 6.0,
            slip_end_mm: 6.0,
            ep: s.ep,
            jacking: JackingEnds::Start,
            anchor_method: AnchorSetMethod::MirrorNumerical,
            angle_rule: AngleRule::Spatial,
            length_rule: LengthRule::ArcLength,
        }
    }
}

/// Result at one station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TendonStation {
    /// Chain x (m).
    pub x: f64,
    /// θ from the start (rad).
    pub theta_from_start: f64,
    /// Duct length from the start (m).
    pub length_from_start: f64,
    /// Stress after friction (MPa).
    pub sigma_after_friction: f64,
    /// Stress after friction and anchorage set (MPa).
    pub sigma_after_anchorage: f64,
    /// σl1 (MPa).
    pub loss_friction: f64,
    /// σl2 (MPa).
    pub loss_anchorage: f64,
}

/// Result of [`tendon_instant_losses`].
#[derive(Debug, Clone, PartialEq)]
pub struct TendonLossResult {
    /// Per station.
    pub stations: Vec<TendonStation>,
    /// Reverse-friction influence length from the start anchor (m; NaN if
    /// not jacked there).  May exceed the tendon length (whole tendon
    /// affected).
    pub lf_start: f64,
    /// Same from the end anchor.
    pub lf_end: f64,
}

/// Friction and anchorage loss distribution along a tendon at the given
/// ascending stations (should include both tendon ends; denser stations
/// give a more accurate numerical anchorage set since σf is interpolated
/// linearly between stations).
pub fn tendon_instant_losses(
    profile: &TendonProfile,
    input: &TendonLossInput,
    stations: &[f64],
) -> TendonLossResult {
    let ang_len = profile.cumulative_angle_length(stations, input.angle_rule, input.length_rule);
    let n = stations.len();
    let th_tot = ang_len.last().map_or(0.0, |v| v.0);
    let l_tot = ang_len.last().map_or(0.0, |v| v.1);
    let (mu, k) = (input.friction.mu, input.friction.k);
    let s_start: Vec<f64> = ang_len.iter().map(|v| v.1).collect();
    let sf_start: Vec<f64> = ang_len
        .iter()
        .map(|v| input.sigma_con * (-(mu * v.0 + k * v.1)).exp())
        .collect();
    let sf_end: Vec<f64> = ang_len
        .iter()
        .map(|v| input.sigma_con * (-(mu * (th_tot - v.0) + k * (l_tot - v.1))).exp())
        .collect();
    let (use_s, use_e) = match input.jacking {
        JackingEnds::Start => (true, false),
        JackingEnds::End => (false, true),
        JackingEnds::Both => (true, true),
    };
    let (mut lf_start, mut lf_end) = (f64::NAN, f64::NAN);
    let mut sa_start = vec![f64::NEG_INFINITY; n];
    let mut sa_end = vec![f64::NEG_INFINITY; n];
    let mut f_start = vec![f64::NEG_INFINITY; n];
    let mut f_end = vec![f64::NEG_INFINITY; n];
    if use_s && n >= 2 {
        let (lf, sa) = anchor_set(
            &s_start,
            &sf_start,
            input.sigma_con,
            input.slip_start_mm,
            input.ep,
            input.anchor_method,
        );
        lf_start = lf;
        sa_start = sa;
        f_start.clone_from(&sf_start);
    }
    if use_e && n >= 2 {
        let s_r: Vec<f64> = s_start.iter().rev().map(|s| l_tot - s).collect();
        let f_r: Vec<f64> = sf_end.iter().rev().cloned().collect();
        let (lf, sa) = anchor_set(
            &s_r,
            &f_r,
            input.sigma_con,
            input.slip_end_mm,
            input.ep,
            input.anchor_method,
        );
        lf_end = lf;
        sa_end = sa.into_iter().rev().collect();
        f_end.clone_from(&sf_end);
    }
    let stations_out = (0..n)
        .map(|i| {
            let sf = f_start[i].max(f_end[i]);
            let sa = sa_start[i].max(sa_end[i]);
            TendonStation {
                x: stations[i],
                theta_from_start: ang_len[i].0,
                length_from_start: ang_len[i].1,
                sigma_after_friction: sf,
                sigma_after_anchorage: sa,
                loss_friction: input.sigma_con - sf,
                loss_anchorage: sf - sa,
            }
        })
        .collect();
    TendonLossResult {
        stations: stations_out,
        lf_start,
        lf_end,
    }
}

/// Anchorage set from one jacking end.  `s` ascending distances (m) from the
/// jacking end (s[0] = 0), `sf` friction stresses.  Returns (lf m, σ after).
fn anchor_set(
    s: &[f64],
    sf: &[f64],
    sigma_con: f64,
    slip_mm: f64,
    ep: f64,
    method: AnchorSetMethod,
) -> (f64, Vec<f64>) {
    const MM: f64 = 1000.0;
    const NI: usize = 400;
    let n = s.len();
    let area = slip_mm * ep; // MPa·mm
    let l = s[n - 1] - s[0];
    if slip_mm <= 0.0 || l <= 0.0 {
        return (0.0, sf.to_vec());
    }
    if method == AnchorSetMethod::AppendixG {
        let (lf, ds) = appendix_g_anchor_set(sigma_con, sf[n - 1], l, slip_mm, ep);
        let dsd = (sigma_con - sf[n - 1]) / (l * MM);
        let out = (0..n)
            .map(|i| {
                let x = s[i] - s[0];
                let loss = if lf <= l {
                    if x < lf { ds * (lf - x) / lf } else { 0.0 }
                } else {
                    ds - 2.0 * x * MM * dsd
                };
                sf[i] - loss
            })
            .collect();
        return (lf, out);
    }
    let expo = method == AnchorSetMethod::ExponentialNumerical;
    let at = |x: f64| interp1(s, sf, x);
    let loss_fn = |x: f64, sl: f64| {
        let v = at(x);
        if expo {
            v - sl * sl / v
        } else {
            2.0 * (v - sl)
        }
    };
    let integral = |lf: f64| {
        let sl = at(s[0] + lf);
        let h = lf / NI as f64;
        let mut acc = 0.0;
        for i in 0..NI {
            let a = loss_fn(s[0] + i as f64 * h, sl);
            let b = loss_fn(s[0] + (i + 1) as f64 * h, sl);
            acc += 0.5 * (a + b) * h;
        }
        acc * MM
    };
    if integral(l) >= area {
        let (mut lo, mut hi) = (0.0, l);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if integral(mid) < area {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let lf = 0.5 * (lo + hi);
        let sl = at(s[0] + lf);
        let out = (0..n)
            .map(|i| {
                if s[i] - s[0] < lf {
                    sf[i] - loss_fn(s[i], sl)
                } else {
                    sf[i]
                }
            })
            .collect();
        (lf, out)
    } else {
        // lf > l: the whole tendon is affected; shift the reverse curve.
        let h = l / NI as f64;
        let (mut int_f, mut int_inv) = (0.0, 0.0);
        for i in 0..NI {
            let a = at(s[0] + i as f64 * h);
            let b = at(s[0] + (i + 1) as f64 * h);
            int_f += 0.5 * (a + b) * h * MM;
            int_inv += 0.5 * (1.0 / a + 1.0 / b) * h * MM;
        }
        let out: Vec<f64> = if expo {
            let kk = (int_f - area) / int_inv;
            sf.iter().map(|v| kk / v).collect()
        } else {
            let d = (2.0 * int_f - area) / (l * MM);
            sf.iter().map(|v| d - v).collect()
        };
        let dsd = (sigma_con - sf[n - 1]) / (l * MM);
        let lf = if dsd > 0.0 {
            (area / dsd).sqrt() / MM
        } else {
            f64::INFINITY
        };
        (lf, out)
    }
}

// ---------------------------------------------------------------------------
// Equivalent nodal loads
// ---------------------------------------------------------------------------

/// Tendon data local to one element: eccentricities along element local y/z,
/// their derivatives w.r.t. local x, and the tendon force P (tension +).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElementTendonPoint {
    /// e_y (m).
    pub ey: f64,
    /// e_z (m).
    pub ez: f64,
    /// de_y/dx.
    pub dey: f64,
    /// de_z/dx.
    pub dez: f64,
    /// Tendon force P.
    pub force: f64,
}

const GAUSS8: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_3, 0.101_228_536_290_376_26),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (-0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_26),
];

/// Consistent equivalent nodal load vector (12, element local, frame3d DOF
/// order and signs) of a tendon on one straight element of length `length`.
///
/// The tendon occupies local x ∈ [`x_from`, `x_to`] ⊂ [0, L] (an anchor
/// inside the element is allowed).  `breaks` are local x values where the
/// geometry or force has kinks (integration is split there).  `n_sub`
/// sub-intervals per piece × 8 Gauss points.
pub fn element_equivalent_nodal_loads(
    length: f64,
    x_from: f64,
    x_to: f64,
    breaks: &[f64],
    n_sub: usize,
    tendon: &dyn Fn(f64) -> ElementTendonPoint,
) -> [f64; 12] {
    let l = length;
    let mut f = [0.0; 12];
    let mut cuts: Vec<f64> = vec![x_from.max(0.0), x_to.min(l)];
    for &b in breaks {
        if b > cuts[0] && b < cuts[1] {
            cuts.push(b);
        }
    }
    cuts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let nsub = n_sub.max(1);
    for w in cuts.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b <= a {
            continue;
        }
        let h = (b - a) / nsub as f64;
        for s in 0..nsub {
            let xa = a + s as f64 * h;
            for &(g, wt) in &GAUSS8 {
                let x = xa + 0.5 * h * (g + 1.0);
                let tp = tendon(x);
                let sp = (1.0 + tp.dey * tp.dey + tp.dez * tp.dez).sqrt();
                let coef = -tp.force / sp * wt * 0.5 * h;
                let d = dof_derivs(x, l);
                for (fk, dd) in f.iter_mut().zip(d.iter()) {
                    // dd = [u', v', v'', w', w'', θx, θx']
                    let (thz, thz_p) = (dd[1], dd[2]);
                    let (thy, thy_p) = (-dd[3], -dd[4]);
                    let upx = dd[0] - thz_p * tp.ey - thz * tp.dey + thy_p * tp.ez + thy * tp.dez;
                    let upy = dd[1] - dd[6] * tp.ez - dd[5] * tp.dez;
                    let upz = dd[3] + dd[6] * tp.ey + dd[5] * tp.dey;
                    *fk += coef * (upx + tp.dey * upy + tp.dez * upz);
                }
            }
        }
    }
    f
}

/// Derivatives of each of the 12 unit DOF fields at local x:
/// [u', v', v'', w', w'', θx, θx'].
fn dof_derivs(x: f64, l: f64) -> [[f64; 7]; 12] {
    let xi = x / l;
    let n1p = (-6.0 * xi + 6.0 * xi * xi) / l;
    let n1pp = (-6.0 + 12.0 * xi) / (l * l);
    let n2p = 1.0 - 4.0 * xi + 3.0 * xi * xi;
    let n2pp = (-4.0 + 6.0 * xi) / l;
    let n3p = (6.0 * xi - 6.0 * xi * xi) / l;
    let n3pp = (6.0 - 12.0 * xi) / (l * l);
    let n4p = -2.0 * xi + 3.0 * xi * xi;
    let n4pp = (-2.0 + 6.0 * xi) / l;
    let mut d = [[0.0; 7]; 12];
    d[0][0] = -1.0 / l;
    d[6][0] = 1.0 / l;
    // v = N1 v_i + N2 θz_i + N3 v_j + N4 θz_j
    d[1][1] = n1p;
    d[1][2] = n1pp;
    d[5][1] = n2p;
    d[5][2] = n2pp;
    d[7][1] = n3p;
    d[7][2] = n3pp;
    d[11][1] = n4p;
    d[11][2] = n4pp;
    // w = N1 w_i − N2 θy_i + N3 w_j − N4 θy_j  (θy = −w')
    d[2][3] = n1p;
    d[2][4] = n1pp;
    d[4][3] = -n2p;
    d[4][4] = -n2pp;
    d[8][3] = n3p;
    d[8][4] = n3pp;
    d[10][3] = -n4p;
    d[10][4] = -n4pp;
    // θx linear
    d[3][5] = 1.0 - xi;
    d[3][6] = -1.0 / l;
    d[9][5] = xi;
    d[9][6] = 1.0 / l;
    d
}

/// An element of the member chain, in chain coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChainElement {
    /// Chain x of node i (m).
    pub x_i: f64,
    /// Chain x of node j (m); x_j > x_i, i.e. element local x must follow
    /// increasing chain x and local y/z must match the profile's y/z.
    pub x_j: f64,
}

/// Equivalent nodal loads (element local) of a tendon over a member chain.
/// `force_at(x)` returns P at chain x (e.g. σ(x)·Ap interpolated from
/// [`tendon_instant_losses`]).  Elements outside the tendon get zeros.
pub fn chain_equivalent_nodal_loads(
    profile: &TendonProfile,
    elements: &[ChainElement],
    force_at: &dyn Fn(f64) -> f64,
    n_sub: usize,
) -> Vec<[f64; 12]> {
    let (xs, xe) = (profile.x_start(), profile.x_end());
    elements
        .iter()
        .map(|el| {
            let l = el.x_j - el.x_i;
            let a = (xs - el.x_i).max(0.0);
            let b = (xe - el.x_i).min(l);
            if b <= a || l <= 0.0 {
                return [0.0; 12];
            }
            let breaks: Vec<f64> = profile.segments.iter().map(|s| s.x1 - el.x_i).collect();
            let tf = |x: f64| {
                let p = profile.eval(el.x_i + x);
                ElementTendonPoint {
                    ey: p.y,
                    ez: p.z,
                    dey: p.dy,
                    dez: p.dz,
                    force: force_at(el.x_i + x),
                }
            };
            element_equivalent_nodal_loads(l, a, b, &breaks, n_sub, &tf)
        })
        .collect()
}

#[cfg(test)]
#[path = "prestress_tests.rs"]
mod tests;
