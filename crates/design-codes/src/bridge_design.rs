//! Bridge design deepening core (round 4 bridge-leaning, 2026-12):
//! steel fatigue (S–N detail categories, bilinear slope with cut-off,
//! Miner damage over a stress-range histogram, equivalent range and
//! life estimate), web stiffeners & local stability (spacing limits,
//! stiffener inertia / area requirements, flange outstand, web shear
//! buckling τ_cr with k_τ, patch-loading bearing), JTG 3362 style
//! crack width for prestressed / RC members and composite deck slabs
//! (with required deck reinforcement estimate), and bearing /
//! expansion-joint selection helpers (reaction-based capacity table,
//! temperature + shrinkage + creep movement, joint gap sizing).
//!
//! Pure functions; the app collects model data and loops over members.
//! **Units:** N, mm, MPa, N·mm unless noted (movement in mm, reactions
//! in kN where stated).
//!
//! **Verification status: every coefficient is partial.**  Formulas are
//! the well-known analogues shared by JTG D64 《公路钢结构桥梁设计规范》,
//! GB 50017, EN 1993-1-5/-1-9 and JTG 3362, transcribed from secondary
//! sources / memory without the printed standards at hand.  Clause
//! numbers are deliberately not cited; each value lives in
//! [`Coefficients`] with provenance so the GUI can edit / reset it.

use crate::time_dependent::{ParamInfo, VerificationStatus};

const SRC_FAT: &str = "JTG D64 / GB 50017 / EN 1993-1-9 style S-N analogue from secondary sources / memory — partial, re-check against the printed standard";
const SRC_STF: &str = "JTG D64 / GB 50017 / EN 1993-1-5 style stiffener and plate-buckling analogue from secondary sources / memory — partial, re-check against the printed standard";
const SRC_CRK: &str = "JTG 3362 style crack-width analogue from secondary sources / memory — partial, re-check against the printed standard";
const SRC_BRG: &str = "bearing / expansion-joint selection analogue from secondary sources / memory — partial, re-check against the printed standard / manufacturer data";
const SRC_MECH: &str = "structural mechanics — method exact, input values partial";

/// Every code-derived coefficient (GUI-editable, all partial).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coefficients {
    // Fatigue
    /// Reference cycles N_C for detail category Δσ_C (2e6).
    pub fatigue_ref_cycles: f64,
    /// First S–N slope exponent m1 above the knee (3).
    pub fatigue_slope_m1: f64,
    /// Second slope exponent m2 below the knee (5).
    pub fatigue_slope_m2: f64,
    /// Knee cycles N_D where slope changes (5e6).
    pub fatigue_knee_cycles: f64,
    /// Cut-off cycles N_L below which ranges cause no damage (1e8).
    pub fatigue_cutoff_cycles: f64,
    /// Fatigue resistance factor γ_Mf (1.0).
    pub fatigue_gamma: f64,
    /// Damage limit D_lim (1.0).
    pub fatigue_damage_limit: f64,
    /// Default design life (years) for life estimate (100).
    pub fatigue_design_life_years: f64,
    // Stiffeners / local stability
    /// Transverse stiffener max spacing as multiple of web height h_w (2.0).
    pub stiff_spacing_hw_mult: f64,
    /// Transverse stiffener max spacing absolute cap (mm, 2000).
    pub stiff_spacing_abs_max: f64,
    /// When h_w/t_w exceeds this, transverse stiffeners required (80).
    pub stiff_required_slenderness: f64,
    /// Required stiffener inertia coefficient: I_req = c·h_w·t_w³·(a/h_w)² style (1.5).
    pub stiff_inertia_coeff: f64,
    /// Stiffener outstand limit b_s/t_s ≤ c·√(235/fy) (13).
    pub stiff_outstand_coeff: f64,
    /// Longitudinal stiffener spacing limit multiple of t_w·√(235/fy) style (40).
    pub long_stiff_spacing_coeff: f64,
    /// Flange outstand limit b/t ≤ c·√(235/fy) (15).
    pub flange_outstand_coeff: f64,
    /// Web shear buckling: τ_cr = k_τ·c·(t_w/h_w)²·E style plate constant
    /// c = π²/(12(1−ν²)) ≈ 0.904; stored editable (0.904).
    pub plate_buckling_const: f64,
    /// Shear buckling resistance factor on τ_cr capped at fy/√3 (1.0).
    pub shear_buckling_factor: f64,
    /// Patch loading: effective loaded length factor on bearing length (1.0).
    pub patch_length_factor: f64,
    /// Patch loading capacity coefficient on t_w²·√(E·fy) style (0.5).
    pub patch_capacity_coeff: f64,
    /// Steel Poisson ratio ν (0.3).
    pub poisson_ratio: f64,
    // Crack width (JTG 3362 style)
    /// C1 surface coefficient: ribbed bars (1.0).
    pub crack_c1_ribbed: f64,
    /// C1 plain bars / strands (1.4).
    pub crack_c1_plain: f64,
    /// C2 long-term coefficient increment: C2 = 1 + c·Ml/Ms (0.5).
    pub crack_c2_coef: f64,
    /// C3 member-type coefficient flexure (1.0).
    pub crack_c3_flexure: f64,
    /// C3 axial tension (1.2).
    pub crack_c3_tension: f64,
    /// Cover cap in crack formula (mm, 50).
    pub crack_cover_max: f64,
    /// ρ_te floor (0.01).
    pub crack_rho_te_min: f64,
    /// Denominator constants: w ∝ 1/(a + b·ρ_te), a (0.36).
    pub crack_denom_a: f64,
    /// Denominator b (1.7).
    pub crack_denom_b: f64,
    /// Crack width limit, RC / allow-crack PSC class B (mm, 0.20).
    pub crack_limit_rc: f64,
    /// Crack width limit, class B with strands (mm, 0.10).
    pub crack_limit_strand: f64,
    /// Deck slab effective tension depth factor on deck thickness (0.5).
    pub deck_tension_depth_factor: f64,
    /// Steel stress limit used for required deck reinforcement (MPa, 200).
    pub deck_sigma_s_limit: f64,
    // Bearing / joint
    /// Bearing capacity safety factor on reaction (1.0).
    pub bearing_capacity_factor: f64,
    /// Laminated rubber bearing allowable pressure (MPa, 10).
    pub bearing_rubber_pressure: f64,
    /// Pot bearing allowable pressure on PTFE (MPa, 30).
    pub bearing_pot_pressure: f64,
    /// Spherical bearing allowable pressure (MPa, 45).
    pub bearing_spherical_pressure: f64,
    /// Thermal expansion coefficient α (1e-5 /°C).
    pub thermal_alpha: f64,
    /// Shrinkage strain for movement (300 µε).
    pub movement_shrinkage_strain: f64,
    /// Creep strain for movement (200 µε).
    pub movement_creep_strain: f64,
    /// Joint gap installation margin each side (mm, 20).
    pub joint_gap_margin: f64,
    /// Joint gap minimum (mm, 40).
    pub joint_gap_min: f64,
}

impl Default for Coefficients {
    fn default() -> Self {
        Self {
            fatigue_ref_cycles: 2.0e6,
            fatigue_slope_m1: 3.0,
            fatigue_slope_m2: 5.0,
            fatigue_knee_cycles: 5.0e6,
            fatigue_cutoff_cycles: 1.0e8,
            fatigue_gamma: 1.0,
            fatigue_damage_limit: 1.0,
            fatigue_design_life_years: 100.0,
            stiff_spacing_hw_mult: 2.0,
            stiff_spacing_abs_max: 2000.0,
            stiff_required_slenderness: 80.0,
            stiff_inertia_coeff: 1.5,
            stiff_outstand_coeff: 13.0,
            long_stiff_spacing_coeff: 40.0,
            flange_outstand_coeff: 15.0,
            plate_buckling_const: 0.904,
            shear_buckling_factor: 1.0,
            patch_length_factor: 1.0,
            patch_capacity_coeff: 0.5,
            poisson_ratio: 0.3,
            crack_c1_ribbed: 1.0,
            crack_c1_plain: 1.4,
            crack_c2_coef: 0.5,
            crack_c3_flexure: 1.0,
            crack_c3_tension: 1.2,
            crack_cover_max: 50.0,
            crack_rho_te_min: 0.01,
            crack_denom_a: 0.36,
            crack_denom_b: 1.7,
            crack_limit_rc: 0.20,
            crack_limit_strand: 0.10,
            deck_tension_depth_factor: 0.5,
            deck_sigma_s_limit: 200.0,
            bearing_capacity_factor: 1.0,
            bearing_rubber_pressure: 10.0,
            bearing_pot_pressure: 30.0,
            bearing_spherical_pressure: 45.0,
            thermal_alpha: 1.0e-5,
            movement_shrinkage_strain: 3.0e-4,
            movement_creep_strain: 2.0e-4,
            joint_gap_margin: 20.0,
            joint_gap_min: 40.0,
        }
    }
}

impl Coefficients {
    pub fn provenance() -> Vec<ParamInfo> {
        let d = Self::default();
        let p = |key, label, unit, default, source| ParamInfo {
            key,
            label,
            unit,
            default,
            status: VerificationStatus::Partial,
            source,
        };
        vec![
            p(
                "fatigue_ref_cycles",
                "疲劳参考循环 NC",
                "",
                d.fatigue_ref_cycles,
                SRC_FAT,
            ),
            p(
                "fatigue_slope_m1",
                "疲劳 S-N 斜率 m1",
                "",
                d.fatigue_slope_m1,
                SRC_FAT,
            ),
            p(
                "fatigue_slope_m2",
                "疲劳 S-N 斜率 m2（膝点下）",
                "",
                d.fatigue_slope_m2,
                SRC_FAT,
            ),
            p(
                "fatigue_knee_cycles",
                "疲劳膝点循环 ND",
                "",
                d.fatigue_knee_cycles,
                SRC_FAT,
            ),
            p(
                "fatigue_cutoff_cycles",
                "疲劳截止循环 NL",
                "",
                d.fatigue_cutoff_cycles,
                SRC_FAT,
            ),
            p(
                "fatigue_gamma",
                "疲劳抗力系数 γMf",
                "",
                d.fatigue_gamma,
                SRC_FAT,
            ),
            p(
                "fatigue_damage_limit",
                "疲劳损伤限值 Dlim",
                "",
                d.fatigue_damage_limit,
                SRC_FAT,
            ),
            p(
                "fatigue_design_life_years",
                "疲劳设计寿命",
                "年",
                d.fatigue_design_life_years,
                SRC_FAT,
            ),
            p(
                "stiff_spacing_hw_mult",
                "横向加劲肋间距上限（×hw）",
                "",
                d.stiff_spacing_hw_mult,
                SRC_STF,
            ),
            p(
                "stiff_spacing_abs_max",
                "横向加劲肋间距绝对上限",
                "mm",
                d.stiff_spacing_abs_max,
                SRC_STF,
            ),
            p(
                "stiff_required_slenderness",
                "需设横向加劲肋 hw/tw 限值",
                "",
                d.stiff_required_slenderness,
                SRC_STF,
            ),
            p(
                "stiff_inertia_coeff",
                "加劲肋惯性矩需求系数",
                "",
                d.stiff_inertia_coeff,
                SRC_STF,
            ),
            p(
                "stiff_outstand_coeff",
                "加劲肋外伸宽厚比系数",
                "",
                d.stiff_outstand_coeff,
                SRC_STF,
            ),
            p(
                "long_stiff_spacing_coeff",
                "纵向加劲肋间距系数",
                "",
                d.long_stiff_spacing_coeff,
                SRC_STF,
            ),
            p(
                "flange_outstand_coeff",
                "翼缘外伸宽厚比系数",
                "",
                d.flange_outstand_coeff,
                SRC_STF,
            ),
            p(
                "plate_buckling_const",
                "板屈曲常数 π²/12(1−ν²)",
                "",
                d.plate_buckling_const,
                SRC_MECH,
            ),
            p(
                "shear_buckling_factor",
                "腹板剪切屈曲抗力系数",
                "",
                d.shear_buckling_factor,
                SRC_STF,
            ),
            p(
                "patch_length_factor",
                "局部承压有效长度系数",
                "",
                d.patch_length_factor,
                SRC_STF,
            ),
            p(
                "patch_capacity_coeff",
                "局部承压承载力系数",
                "",
                d.patch_capacity_coeff,
                SRC_STF,
            ),
            p(
                "poisson_ratio",
                "钢材泊松比 ν",
                "",
                d.poisson_ratio,
                SRC_MECH,
            ),
            p(
                "crack_c1_ribbed",
                "裂缝 C1（带肋钢筋）",
                "",
                d.crack_c1_ribbed,
                SRC_CRK,
            ),
            p(
                "crack_c1_plain",
                "裂缝 C1（光圆/钢绞线）",
                "",
                d.crack_c1_plain,
                SRC_CRK,
            ),
            p(
                "crack_c2_coef",
                "裂缝 C2 长期系数增量",
                "",
                d.crack_c2_coef,
                SRC_CRK,
            ),
            p(
                "crack_c3_flexure",
                "裂缝 C3（受弯）",
                "",
                d.crack_c3_flexure,
                SRC_CRK,
            ),
            p(
                "crack_c3_tension",
                "裂缝 C3（轴拉）",
                "",
                d.crack_c3_tension,
                SRC_CRK,
            ),
            p(
                "crack_cover_max",
                "裂缝公式保护层上限",
                "mm",
                d.crack_cover_max,
                SRC_CRK,
            ),
            p(
                "crack_rho_te_min",
                "裂缝 ρte 下限",
                "",
                d.crack_rho_te_min,
                SRC_CRK,
            ),
            p(
                "crack_denom_a",
                "裂缝分母常数 a",
                "",
                d.crack_denom_a,
                SRC_CRK,
            ),
            p(
                "crack_denom_b",
                "裂缝分母系数 b",
                "",
                d.crack_denom_b,
                SRC_CRK,
            ),
            p(
                "crack_limit_rc",
                "裂缝宽度限值（RC/B类）",
                "mm",
                d.crack_limit_rc,
                SRC_CRK,
            ),
            p(
                "crack_limit_strand",
                "裂缝宽度限值（B类钢绞线）",
                "mm",
                d.crack_limit_strand,
                SRC_CRK,
            ),
            p(
                "deck_tension_depth_factor",
                "桥面板受拉有效高度系数",
                "",
                d.deck_tension_depth_factor,
                SRC_CRK,
            ),
            p(
                "deck_sigma_s_limit",
                "桥面板钢筋应力限值（配筋估算）",
                "MPa",
                d.deck_sigma_s_limit,
                SRC_CRK,
            ),
            p(
                "bearing_capacity_factor",
                "支座承载力系数",
                "",
                d.bearing_capacity_factor,
                SRC_BRG,
            ),
            p(
                "bearing_rubber_pressure",
                "板式橡胶支座容许压应力",
                "MPa",
                d.bearing_rubber_pressure,
                SRC_BRG,
            ),
            p(
                "bearing_pot_pressure",
                "盆式支座容许压应力",
                "MPa",
                d.bearing_pot_pressure,
                SRC_BRG,
            ),
            p(
                "bearing_spherical_pressure",
                "球型支座容许压应力",
                "MPa",
                d.bearing_spherical_pressure,
                SRC_BRG,
            ),
            p(
                "thermal_alpha",
                "线膨胀系数 α",
                "1/°C",
                d.thermal_alpha,
                SRC_BRG,
            ),
            p(
                "movement_shrinkage_strain",
                "位移收缩应变",
                "",
                d.movement_shrinkage_strain,
                SRC_BRG,
            ),
            p(
                "movement_creep_strain",
                "位移徐变应变",
                "",
                d.movement_creep_strain,
                SRC_BRG,
            ),
            p(
                "joint_gap_margin",
                "伸缩缝安装余量（单侧）",
                "mm",
                d.joint_gap_margin,
                SRC_BRG,
            ),
            p(
                "joint_gap_min",
                "伸缩缝最小缝宽",
                "mm",
                d.joint_gap_min,
                SRC_BRG,
            ),
        ]
    }
}

// ── Fatigue ──────────────────────────────────────────────────────────────

/// One histogram bin: stress range (MPa) occurring `cycles` times over
/// the design life.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FatigueBin {
    pub delta_sigma: f64,
    pub cycles: f64,
}

/// Allowable stress range at `n` cycles for detail category `dc`
/// (Δσ_C at N_C), bilinear S–N with cut-off: above knee slope m1,
/// between knee and cut-off slope m2 through the knee point, beyond
/// cut-off the cut-off range (ranges below it cause no damage).
pub fn sn_allowable(dc: f64, n: f64, c: &Coefficients) -> f64 {
    if dc <= 0.0 || n <= 0.0 {
        return 0.0;
    }
    let knee_range =
        dc * (c.fatigue_ref_cycles / c.fatigue_knee_cycles).powf(1.0 / c.fatigue_slope_m1);
    let range = if n <= c.fatigue_knee_cycles {
        dc * (c.fatigue_ref_cycles / n).powf(1.0 / c.fatigue_slope_m1)
    } else if n <= c.fatigue_cutoff_cycles {
        knee_range * (c.fatigue_knee_cycles / n).powf(1.0 / c.fatigue_slope_m2)
    } else {
        knee_range
            * (c.fatigue_knee_cycles / c.fatigue_cutoff_cycles).powf(1.0 / c.fatigue_slope_m2)
    };
    range / c.fatigue_gamma.max(1e-9)
}

/// Cycles to failure N at stress range `ds` for detail category `dc`;
/// `f64::INFINITY` below the cut-off range.
pub fn sn_cycles(dc: f64, ds: f64, c: &Coefficients) -> f64 {
    let ds = ds.abs() * c.fatigue_gamma;
    if dc <= 0.0 || ds <= 0.0 {
        return f64::INFINITY;
    }
    let knee_range =
        dc * (c.fatigue_ref_cycles / c.fatigue_knee_cycles).powf(1.0 / c.fatigue_slope_m1);
    let cutoff_range = knee_range
        * (c.fatigue_knee_cycles / c.fatigue_cutoff_cycles).powf(1.0 / c.fatigue_slope_m2);
    if ds < cutoff_range {
        return f64::INFINITY;
    }
    if ds >= knee_range {
        c.fatigue_ref_cycles * (dc / ds).powf(c.fatigue_slope_m1)
    } else {
        c.fatigue_knee_cycles * (knee_range / ds).powf(c.fatigue_slope_m2)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FatigueDamage {
    /// Miner damage sum D = Σ n/N.
    pub damage: f64,
    /// D / D_lim (≤1 passes).
    pub ratio: f64,
    /// Equivalent constant-amplitude range at N_C giving same damage.
    pub equivalent_range: f64,
    /// Estimated fatigue life (years) = design life / D.
    pub life_years: f64,
    /// Governing bin index (max n/N), usize::MAX when empty.
    pub governing_bin: usize,
}

/// Miner damage over a histogram.  `design_life_years` ≤0 uses the
/// coefficient default.
pub fn fatigue_damage(
    dc: f64,
    bins: &[FatigueBin],
    design_life_years: f64,
    c: &Coefficients,
) -> FatigueDamage {
    let mut damage = 0.0;
    let mut gov = usize::MAX;
    let mut gov_d = 0.0;
    for (i, b) in bins.iter().enumerate() {
        let n_allow = sn_cycles(dc, b.delta_sigma, c);
        let d = if n_allow.is_finite() && n_allow > 0.0 {
            b.cycles.max(0.0) / n_allow
        } else {
            0.0
        };
        damage += d;
        if d > gov_d {
            gov_d = d;
            gov = i;
        }
    }
    // Equivalent range at N_C: N_eq = N_C / D → invert S–N at N_C/D.
    let equivalent_range = if damage > 0.0 {
        sn_allowable(dc, c.fatigue_ref_cycles / damage, c) * c.fatigue_gamma
    } else {
        0.0
    };
    let life = if design_life_years > 0.0 {
        design_life_years
    } else {
        c.fatigue_design_life_years
    };
    FatigueDamage {
        damage,
        ratio: damage / c.fatigue_damage_limit.max(1e-9),
        equivalent_range,
        life_years: if damage > 0.0 {
            life / damage
        } else {
            f64::INFINITY
        },
        governing_bin: gov,
    }
}

/// Rainflow-lite: extract turning points from a stress history and
/// count half/full cycles with a simple three-point rainflow
/// (partial: residue counted as half cycles).  Returns bins merged by
/// rounded range (0.1 MPa).  `scale` multiplies ranges (e.g. cycles
/// per history × histories over life is applied by caller via cycles).
pub fn rainflow_bins(history: &[f64], repetitions: f64) -> Vec<FatigueBin> {
    // Turning points only.
    let mut pts: Vec<f64> = Vec::new();
    for &v in history {
        if pts.last().map(|&l| (l - v).abs() > 1e-12).unwrap_or(true) {
            pts.push(v);
        }
    }
    let mut tp: Vec<f64> = Vec::new();
    for i in 0..pts.len() {
        if i == 0 || i + 1 == pts.len() {
            tp.push(pts[i]);
        } else {
            let (a, b, d) = (pts[i - 1], pts[i], pts[i + 1]);
            if (b - a) * (d - b) < 0.0 {
                tp.push(b);
            }
        }
    }
    let mut bins: Vec<FatigueBin> = Vec::new();
    let add = |range: f64, cycles: f64, bins: &mut Vec<FatigueBin>| {
        if range <= 1e-9 || cycles <= 0.0 {
            return;
        }
        let key = (range * 10.0).round();
        if let Some(b) = bins
            .iter_mut()
            .find(|b| (b.delta_sigma * 10.0).round() == key)
        {
            b.cycles += cycles;
        } else {
            bins.push(FatigueBin {
                delta_sigma: range,
                cycles,
            });
        }
    };
    // Three-point rainflow on a stack.
    let mut stack: Vec<f64> = Vec::new();
    for &v in &tp {
        stack.push(v);
        while stack.len() >= 3 {
            let n = stack.len();
            let r1 = (stack[n - 2] - stack[n - 3]).abs();
            let r2 = (stack[n - 1] - stack[n - 2]).abs();
            if r1 <= r2 {
                add(r1, repetitions, &mut bins);
                let last = stack.pop().unwrap();
                stack.pop();
                stack.pop();
                stack.push(last);
            } else {
                break;
            }
        }
    }
    // Residue as half cycles.
    for w in stack.windows(2) {
        add((w[1] - w[0]).abs(), 0.5 * repetitions, &mut bins);
    }
    bins.sort_by(|a, b| b.delta_sigma.partial_cmp(&a.delta_sigma).unwrap());
    bins
}

// ── Stiffeners & local stability ─────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StiffenerInput {
    /// Web clear height h_w, thickness t_w (mm).
    pub web_height: f64,
    pub web_thickness: f64,
    /// Transverse stiffener spacing a (mm); 0 = none provided.
    pub spacing: f64,
    /// Stiffener outstand width b_s and thickness t_s (mm), one side.
    pub stiff_width: f64,
    pub stiff_thickness: f64,
    /// Double-sided stiffeners.
    pub double_sided: bool,
    /// Longitudinal stiffener spacing (mm); 0 = none.
    pub long_spacing: f64,
    /// Flange outstand (mm) and thickness (mm).
    pub flange_outstand: f64,
    pub flange_thickness: f64,
    pub fy: f64,
    pub es: f64,
    /// Design shear force V (N) for web shear buckling; 0 = skip.
    pub shear_force: f64,
    /// Patch load F (N) and bearing length s_s (mm); 0 = skip.
    pub patch_force: f64,
    pub bearing_length: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StiffenerCheck {
    pub web_slenderness: f64,
    pub stiffeners_required: bool,
    pub spacing_limit: f64,
    pub spacing_ratio: f64,
    /// Provided / required stiffener inertia (mm⁴).
    pub inertia_provided: f64,
    pub inertia_required: f64,
    pub inertia_ratio: f64,
    pub outstand_ratio: f64,
    pub long_spacing_limit: f64,
    pub long_spacing_ratio: f64,
    pub flange_outstand_ratio: f64,
    /// Shear buckling coefficient k_τ and critical shear stress (MPa).
    pub k_tau: f64,
    pub tau_cr: f64,
    pub tau_demand: f64,
    pub shear_ratio: f64,
    /// Patch-loading capacity (N) and ratio.
    pub patch_capacity: f64,
    pub patch_ratio: f64,
    /// Governing ratio over all sub-checks.
    pub ratio: f64,
}

/// Shear buckling coefficient k_τ for a simply supported panel
/// a (stiffener spacing) × h_w (EN 1993-1-5 style, partial):
/// a/h ≥ 1: k = 5.34 + 4(h/a)²; a/h < 1: k = 4 + 5.34(h/a)².
/// No stiffeners (a ≤ 0) → long panel k = 5.34.
pub fn k_tau(spacing: f64, web_height: f64) -> f64 {
    if spacing <= 0.0 || web_height <= 0.0 {
        return 5.34;
    }
    let r = web_height / spacing;
    if spacing >= web_height {
        5.34 + 4.0 * r * r
    } else {
        4.0 + 5.34 * r * r
    }
}

pub fn stiffener_check(i: &StiffenerInput, c: &Coefficients) -> StiffenerCheck {
    let (hw, tw) = (i.web_height.max(1e-9), i.web_thickness.max(1e-9));
    let slenderness = hw / tw;
    let required = slenderness > c.stiff_required_slenderness;
    let spacing_limit = (c.stiff_spacing_hw_mult * hw).min(c.stiff_spacing_abs_max);
    let spacing_ratio = if i.spacing > 0.0 {
        i.spacing / spacing_limit
    } else if required {
        f64::INFINITY
    } else {
        0.0
    };
    // Stiffener inertia about web face (one side: b_s³·t_s/3; double: ×2
    // plus parallel-axis approximated by full-width plate (2b_s)³t_s/12).
    let inertia_provided = if i.double_sided {
        (2.0 * i.stiff_width).powi(3) * i.stiff_thickness / 12.0
    } else {
        i.stiff_width.powi(3) * i.stiff_thickness / 3.0
    };
    let a_eff = if i.spacing > 0.0 {
        i.spacing
    } else {
        spacing_limit
    };
    let inertia_required = c.stiff_inertia_coeff * hw * tw.powi(3) * (a_eff / hw).powi(2).max(1.0);
    let inertia_ratio = if i.spacing > 0.0 || required {
        if inertia_provided > 0.0 {
            inertia_required / inertia_provided
        } else {
            f64::INFINITY
        }
    } else {
        0.0
    };
    let sqrt235 = (235.0 / i.fy.max(1e-9)).sqrt();
    let outstand_ratio = if i.stiff_thickness > 0.0 {
        (i.stiff_width / i.stiff_thickness) / (c.stiff_outstand_coeff * sqrt235)
    } else {
        0.0
    };
    let long_spacing_limit = c.long_stiff_spacing_coeff * tw * sqrt235;
    let long_spacing_ratio = if i.long_spacing > 0.0 {
        i.long_spacing / long_spacing_limit
    } else {
        0.0
    };
    let flange_outstand_ratio = if i.flange_thickness > 0.0 {
        (i.flange_outstand / i.flange_thickness) / (c.flange_outstand_coeff * sqrt235)
    } else {
        0.0
    };
    let kt = k_tau(i.spacing, hw);
    let tau_cr_raw = kt * c.plate_buckling_const * i.es * (tw / hw).powi(2);
    let tau_cr = tau_cr_raw.min(i.fy / 3.0_f64.sqrt());
    let tau_demand = i.shear_force.abs() / (hw * tw);
    let shear_ratio = if i.shear_force.abs() > 0.0 {
        tau_demand / (c.shear_buckling_factor * tau_cr).max(1e-9)
    } else {
        0.0
    };
    // Patch loading (launching / bearing stiffener simplified, partial):
    // F_R = coeff · t_w² · √(E·fy) · (1 + s_s/h_w) style.
    let patch_capacity = c.patch_capacity_coeff
        * tw
        * tw
        * (i.es * i.fy).sqrt()
        * (1.0 + c.patch_length_factor * i.bearing_length / hw);
    let patch_ratio = if i.patch_force.abs() > 0.0 {
        i.patch_force.abs() / patch_capacity.max(1e-9)
    } else {
        0.0
    };
    let ratio = [
        spacing_ratio,
        inertia_ratio,
        outstand_ratio,
        long_spacing_ratio,
        flange_outstand_ratio,
        shear_ratio,
        patch_ratio,
    ]
    .into_iter()
    .fold(0.0_f64, f64::max);
    StiffenerCheck {
        web_slenderness: slenderness,
        stiffeners_required: required,
        spacing_limit,
        spacing_ratio,
        inertia_provided,
        inertia_required,
        inertia_ratio,
        outstand_ratio,
        long_spacing_limit,
        long_spacing_ratio,
        flange_outstand_ratio,
        k_tau: kt,
        tau_cr,
        tau_demand,
        shear_ratio,
        patch_capacity,
        patch_ratio,
        ratio,
    }
}

// ── Crack width ──────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrackInput {
    /// Steel stress σ_ss (MPa, tension positive).
    pub sigma_ss: f64,
    pub es: f64,
    /// Cover c (mm) and bar diameter d (mm).
    pub cover: f64,
    pub bar_dia: f64,
    /// Effective reinforcement ratio ρ_te = As/A_te.
    pub rho_te: f64,
    /// Ml/Ms long-term ratio for C2.
    pub ml_over_ms: f64,
    /// Plain bars / strands (C1 plain) vs ribbed.
    pub plain: bool,
    /// Axial tension member (C3 tension) vs flexure.
    pub tension_member: bool,
}

/// JTG 3362 style crack width w (mm):
/// w = C1·C2·C3·σ_ss/E_s·(c+d)/(a+b·ρ_te).
pub fn crack_width(i: &CrackInput, c: &Coefficients) -> f64 {
    let c1 = if i.plain {
        c.crack_c1_plain
    } else {
        c.crack_c1_ribbed
    };
    let c2 = 1.0 + c.crack_c2_coef * i.ml_over_ms.max(0.0);
    let c3 = if i.tension_member {
        c.crack_c3_tension
    } else {
        c.crack_c3_flexure
    };
    let rho = i.rho_te.clamp(c.crack_rho_te_min, 1.0);
    let cover = i.cover.min(c.crack_cover_max);
    (c1 * c2 * c3 * i.sigma_ss.max(0.0) / i.es.max(1e-9) * (cover + i.bar_dia)
        / (c.crack_denom_a + c.crack_denom_b * rho))
        .max(0.0)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeckCrackCheck {
    /// Deck tensile stress driving cracking (MPa, tension positive).
    pub sigma_ct: f64,
    /// Steel stress after cracking σ_s ≈ σ_ct·A_te/As (MPa).
    pub sigma_ss: f64,
    pub crack_width: f64,
    pub crack_limit: f64,
    pub ratio: f64,
    /// Required deck reinforcement (mm² per m width) to meet the
    /// crack limit / steel-stress limit, whichever governs.
    pub required_as_per_m: f64,
    /// Provided reinforcement (mm²/m).
    pub provided_as_per_m: f64,
}

/// Composite deck slab crack check: uncracked deck tensile stress
/// σ_ct (from staged shrinkage/temperature/live accumulation) is
/// released into the longitudinal reinforcement over the effective
/// tension area A_te = factor·t_c·1000 per metre.  Required As solves
/// both σ_s ≤ limit and w ≤ limit (bisection on As, w decreasing).
#[allow(clippy::too_many_arguments)]
pub fn deck_crack_check(
    sigma_ct: f64,
    deck_thickness: f64,
    provided_as_per_m: f64,
    cover: f64,
    bar_dia: f64,
    es: f64,
    strand: bool,
    c: &Coefficients,
) -> DeckCrackCheck {
    let a_te = c.deck_tension_depth_factor * deck_thickness * 1000.0;
    let tension_force = sigma_ct.max(0.0) * a_te; // N per m
    let limit = if strand {
        c.crack_limit_strand
    } else {
        c.crack_limit_rc
    };
    let eval = |as_m: f64| -> (f64, f64) {
        let sigma_ss = if as_m > 0.0 {
            tension_force / as_m
        } else {
            f64::INFINITY
        };
        let w = crack_width(
            &CrackInput {
                sigma_ss: sigma_ss.min(1e6),
                es,
                cover,
                bar_dia,
                rho_te: if a_te > 0.0 { as_m / a_te } else { 0.0 },
                ml_over_ms: 1.0,
                plain: strand,
                tension_member: true,
            },
            c,
        );
        (sigma_ss, w)
    };
    let (sigma_ss, w) = eval(provided_as_per_m);
    // Required As: bisection, w and σ_s both decrease with As.
    let ok = |as_m: f64| {
        let (s, ww) = eval(as_m);
        s <= c.deck_sigma_s_limit && ww <= limit
    };
    let required = if tension_force <= 0.0 {
        0.0
    } else if ok(1.0) {
        1.0
    } else {
        let (mut lo, mut hi) = (1.0_f64, 1.0e6_f64);
        if !ok(hi) {
            hi
        } else {
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                if ok(mid) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            hi
        }
    };
    DeckCrackCheck {
        sigma_ct,
        sigma_ss,
        crack_width: w,
        crack_limit: limit,
        ratio: if limit > 0.0 {
            w / limit
        } else {
            f64::INFINITY
        },
        required_as_per_m: required,
        provided_as_per_m,
    }
}

// ── Bearing & expansion joint ────────────────────────────────────────────

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BearingKind {
    LaminatedRubber,
    Pot,
    Spherical,
}

impl BearingKind {
    pub fn label(self) -> &'static str {
        match self {
            BearingKind::LaminatedRubber => "Laminated rubber bearing 板式橡胶支座",
            BearingKind::Pot => "Pot bearing 盆式支座",
            BearingKind::Spherical => "Spherical bearing 球型支座",
        }
    }
    pub fn allowable_pressure(self, c: &Coefficients) -> f64 {
        match self {
            BearingKind::LaminatedRubber => c.bearing_rubber_pressure,
            BearingKind::Pot => c.bearing_pot_pressure,
            BearingKind::Spherical => c.bearing_spherical_pressure,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BearingCheck {
    pub kind: BearingKind,
    /// Design reaction (kN).
    pub reaction_kn: f64,
    /// Required bearing plan area (mm²) and equivalent square side (mm).
    pub required_area: f64,
    pub required_side: f64,
    /// Provided area (mm²); 0 = not entered.
    pub provided_area: f64,
    /// Pressure ratio (reaction/area)/allowable; 0 when no area given.
    pub ratio: f64,
    /// Recommended kind by reaction magnitude (partial thresholds in
    /// `recommend_bearing`).
    pub recommended: BearingKind,
}

/// Recommended bearing kind by reaction (partial rule of thumb):
/// ≤ 2000 kN rubber, ≤ 10000 kN pot, above spherical.
pub fn recommend_bearing(reaction_kn: f64) -> BearingKind {
    let r = reaction_kn.abs();
    if r <= 2000.0 {
        BearingKind::LaminatedRubber
    } else if r <= 10000.0 {
        BearingKind::Pot
    } else {
        BearingKind::Spherical
    }
}

pub fn bearing_check(
    kind: BearingKind,
    reaction_kn: f64,
    provided_area: f64,
    c: &Coefficients,
) -> BearingCheck {
    let p = kind.allowable_pressure(c).max(1e-9);
    let required_area = c.bearing_capacity_factor * reaction_kn.abs() * 1000.0 / p;
    BearingCheck {
        kind,
        reaction_kn,
        required_area,
        required_side: required_area.sqrt(),
        provided_area,
        ratio: if provided_area > 0.0 {
            required_area / provided_area
        } else {
            0.0
        },
        recommended: recommend_bearing(reaction_kn),
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovementInput {
    /// Expansion length L (mm) from fixed point to joint/bearing.
    pub length: f64,
    /// Temperature rise / fall from installation (°C, positive values).
    pub delta_t_rise: f64,
    pub delta_t_fall: f64,
    /// Include shrinkage + creep shortening.
    pub include_shrinkage_creep: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovementResult {
    /// Opening movement (joint widens): cooling + shrinkage + creep.
    pub opening: f64,
    /// Closing movement: heating.
    pub closing: f64,
    pub total_range: f64,
    /// Required joint gap at installation (mm).
    pub required_gap: f64,
}

pub fn movement(i: &MovementInput, c: &Coefficients) -> MovementResult {
    let l = i.length.max(0.0);
    let closing = c.thermal_alpha * i.delta_t_rise.max(0.0) * l;
    let mut opening = c.thermal_alpha * i.delta_t_fall.max(0.0) * l;
    if i.include_shrinkage_creep {
        opening += (c.movement_shrinkage_strain + c.movement_creep_strain) * l;
    }
    MovementResult {
        opening,
        closing,
        total_range: opening + closing,
        required_gap: (closing + 2.0 * c.joint_gap_margin).max(c.joint_gap_min),
    }
}

#[cfg(test)]
#[path = "bridge_design_tests.rs"]
mod tests;
