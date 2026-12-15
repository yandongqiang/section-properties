//! Bridge design deepening model layer (round 4 bridge-leaning,
//! 2026-12): steel fatigue (detail categories, Miner damage over an
//! editable stress-range histogram or a constant-amplitude envelope
//! range from the fatigue combinations / moving-load envelope),
//! stiffeners & local stability, JTG 3362 style crack width (manual
//! PSC/RC members + composite deck slab fed by the composite staged
//! stresses, closing the composite demo deck-tension NG with a
//! crack-width check and required deck reinforcement), and bearing /
//! expansion-joint selection from support reactions and movement.
//!
//! [`BridgeDesignData`] lives in `LoadsData::bridge_design` (serde
//! defaults, default skipped, old files open unchanged); GUI edits go
//! through `EditModel::edit_loads` (one undo step).  All coefficients
//! are partial (see design-codes `bridge_design`).

use std::collections::HashMap;

use design_codes::bridge_design as bd;
use design_codes::composite as comp;
use nx_i18n::trf;
use serde::{Deserialize, Serialize};

use crate::app_state::AnalysisResult;
use crate::composite_design;
use crate::edit_model::{EditModel, MemberId};

// ── Coefficient mirror (serde) ───────────────────────────────────────────

macro_rules! coeff_mirror {
    ($name:ident, $ty:ty, [$($f:ident),* $(,)?]) => {
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct $name { $(pub $f: f64,)* }
        impl Default for $name {
            fn default() -> Self { Self::from(<$ty>::default()) }
        }
        impl From<$ty> for $name {
            fn from(c: $ty) -> Self { Self { $($f: c.$f,)* } }
        }
        impl $name {
            pub fn to_crate(&self) -> $ty {
                let mut c = <$ty>::default();
                $(c.$f = self.$f;)*
                c
            }
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
            pub fn is_default(&self) -> bool { *self == Self::default() }
        }
    };
}

coeff_mirror!(
    BridgeCoeffMirror,
    bd::Coefficients,
    [
        fatigue_ref_cycles,
        fatigue_slope_m1,
        fatigue_slope_m2,
        fatigue_knee_cycles,
        fatigue_cutoff_cycles,
        fatigue_gamma,
        fatigue_damage_limit,
        fatigue_design_life_years,
        stiff_spacing_hw_mult,
        stiff_spacing_abs_max,
        stiff_required_slenderness,
        stiff_inertia_coeff,
        stiff_outstand_coeff,
        long_stiff_spacing_coeff,
        flange_outstand_coeff,
        plate_buckling_const,
        shear_buckling_factor,
        patch_length_factor,
        patch_capacity_coeff,
        poisson_ratio,
        crack_c1_ribbed,
        crack_c1_plain,
        crack_c2_coef,
        crack_c3_flexure,
        crack_c3_tension,
        crack_cover_max,
        crack_rho_te_min,
        crack_denom_a,
        crack_denom_b,
        crack_limit_rc,
        crack_limit_strand,
        deck_tension_depth_factor,
        deck_sigma_s_limit,
        bearing_capacity_factor,
        bearing_rubber_pressure,
        bearing_pot_pressure,
        bearing_spherical_pressure,
        thermal_alpha,
        movement_shrinkage_strain,
        movement_creep_strain,
        joint_gap_margin,
        joint_gap_min,
    ]
);

// ── Input data ───────────────────────────────────────────────────────────

/// Fatigue assignment for one steel / composite girder member or a
/// connection detail located on that member.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FatigueParam {
    pub member: u32,
    pub exclude: bool,
    /// Detail category Δσ_C (MPa).
    pub detail_category: f64,
    /// Detail description (free text, e.g. welded cover plate end).
    pub detail_name: String,
    /// Design cycles for the constant-amplitude envelope range
    /// (used when `histogram` is empty).
    pub cycles: f64,
    /// Stress-range histogram bins `[Δσ MPa, cycles]` over the design
    /// life; empty = single bin from the combination envelope range.
    pub histogram: Vec<[f64; 2]>,
    /// Section modulus override (mm³); 0 = composite short-term steel
    /// bottom modulus when the member has a composite assignment.
    pub section_modulus: f64,
    /// Stress concentration / detail factor on Δσ (1.0).
    pub stress_factor: f64,
}

impl Default for FatigueParam {
    fn default() -> Self {
        Self {
            member: 0,
            exclude: false,
            detail_category: 90.0,
            detail_name: String::new(),
            cycles: 2.0e6,
            histogram: Vec::new(),
            section_modulus: 0.0,
            stress_factor: 1.0,
        }
    }
}

/// Stiffener / local-stability assignment for one girder member.
/// Zero geometry fields inherit the composite section definition when
/// the member has one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StiffenerParam {
    pub member: u32,
    pub exclude: bool,
    pub web_height: f64,
    pub web_thickness: f64,
    /// Transverse stiffener spacing a (mm); 0 = none.
    pub spacing: f64,
    pub stiff_width: f64,
    pub stiff_thickness: f64,
    pub double_sided: bool,
    /// Longitudinal stiffener spacing (mm); 0 = none.
    pub long_spacing: f64,
    pub flange_outstand: f64,
    pub flange_thickness: f64,
    pub fy: f64,
    /// Patch load override (kN); 0 = skip patch check.
    pub patch_force_kn: f64,
    pub bearing_length: f64,
}

impl Default for StiffenerParam {
    fn default() -> Self {
        Self {
            member: 0,
            exclude: false,
            web_height: 0.0,
            web_thickness: 0.0,
            spacing: 1400.0,
            stiff_width: 140.0,
            stiff_thickness: 12.0,
            double_sided: false,
            long_spacing: 0.0,
            flange_outstand: 0.0,
            flange_thickness: 0.0,
            fy: 345.0,
            patch_force_kn: 0.0,
            bearing_length: 200.0,
        }
    }
}

/// Manual crack-width assignment (PSC class B / RC member): steel
/// stress entered directly (from PSC design or hand calc).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CrackParam {
    pub member: u32,
    pub exclude: bool,
    /// Steel stress σ_ss (MPa).
    pub sigma_ss: f64,
    pub cover: f64,
    pub bar_dia: f64,
    pub rho_te: f64,
    pub ml_over_ms: f64,
    pub plain: bool,
    pub tension_member: bool,
    /// Crack limit override (mm); 0 = coefficient (strand → strand limit).
    pub limit: f64,
}

impl Default for CrackParam {
    fn default() -> Self {
        Self {
            member: 0,
            exclude: false,
            sigma_ss: 180.0,
            cover: 30.0,
            bar_dia: 16.0,
            rho_te: 0.02,
            ml_over_ms: 0.8,
            plain: false,
            tension_member: false,
            limit: 0.0,
        }
    }
}

/// Bearing + expansion-joint assignment at a support node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BearingParam {
    pub node: u32,
    pub exclude: bool,
    /// 0 laminated rubber, 1 pot, 2 spherical.
    pub kind: u8,
    /// Provided plan area (mm²); 0 = sizing only.
    pub provided_area: f64,
    /// Reaction override (kN); 0 = max |Rz| over ULS combinations.
    pub reaction_override_kn: f64,
    /// Expansion length from fixed point (m).
    pub expansion_length_m: f64,
    pub delta_t_rise: f64,
    pub delta_t_fall: f64,
    pub include_shrinkage_creep: bool,
    /// Provided joint gap (mm); 0 = sizing only.
    pub provided_gap: f64,
}

impl Default for BearingParam {
    fn default() -> Self {
        Self {
            node: 0,
            exclude: false,
            kind: 1,
            provided_area: 0.0,
            reaction_override_kn: 0.0,
            expansion_length_m: 30.0,
            delta_t_rise: 25.0,
            delta_t_fall: 25.0,
            include_shrinkage_creep: true,
            provided_gap: 0.0,
        }
    }
}

/// Bridge-design input (fatigue + stiffeners + crack + bearings).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BridgeDesignData {
    pub coeff: BridgeCoeffMirror,
    /// Bending axis: 2 = local z (My/Vz), 1 = local y (Mz/Vy).
    pub axis: u8,
    /// Fatigue combination ids (envelope range); empty = all combos.
    pub combos_fatigue: Vec<u32>,
    /// ULS combination ids (shear / reaction); empty = all combos.
    pub combos_uls: Vec<u32>,
    pub fatigue: Vec<FatigueParam>,
    pub stiffeners: Vec<StiffenerParam>,
    pub cracks: Vec<CrackParam>,
    pub bearings: Vec<BearingParam>,
    /// Run the composite deck crack check for composite members.
    pub deck_crack: bool,
    /// Deck reinforcement cover (mm) / bar dia (mm) for deck crack.
    pub deck_cover: f64,
    pub deck_bar_dia: f64,
    /// Deck longitudinal reinforcement override (mm²/m); 0 = from the
    /// composite section rebar area / b_eff.
    pub deck_as_per_m: f64,
}

impl Default for BridgeDesignData {
    fn default() -> Self {
        Self {
            coeff: BridgeCoeffMirror::default(),
            axis: 2,
            combos_fatigue: Vec::new(),
            combos_uls: Vec::new(),
            fatigue: Vec::new(),
            stiffeners: Vec::new(),
            cracks: Vec::new(),
            bearings: Vec::new(),
            deck_crack: true,
            deck_cover: 30.0,
            deck_bar_dia: 16.0,
            deck_as_per_m: 0.0,
        }
    }
}

impl BridgeDesignData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=2).contains(&self.axis) {
            return Err(trf!(
                "bending axis must be 1 (local y) or 2 (local z)",
                "弯曲轴必须为 1（局部 y）或 2（局部 z）"
            ));
        }
        for p in &self.fatigue {
            if !(p.detail_category > 0.0 && p.cycles > 0.0 && p.stress_factor > 0.0) {
                return Err(trf!(
                    "fatigue member {member}: detail category, cycles and stress factor must be positive",
                    "疲劳构件 {member}：细节类别、循环次数与应力系数必须为正",
                    member = p.member
                ));
            }
            for b in &p.histogram {
                if b[0] < 0.0 || b[1] < 0.0 {
                    return Err(trf!(
                        "fatigue member {member}: histogram bins must be non-negative",
                        "疲劳构件 {member}：直方图分档不得为负",
                        member = p.member
                    ));
                }
            }
        }
        for p in &self.bearings {
            if p.kind > 2 {
                return Err(trf!(
                    "bearing node {node}: kind must be 0 rubber / 1 pot / 2 spherical",
                    "支座节点 {node}：类型须为 0 板式橡胶 / 1 盆式 / 2 球型",
                    node = p.node
                ));
            }
        }
        Ok(())
    }
}

// ── Results ──────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeRow {
    /// Member id, or node id for bearing rows (`is_node`).
    pub member: u32,
    pub is_node: bool,
    pub end: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub detail: Vec<(&'static str, f64)>,
}

impl BridgeRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct BridgeMemberSummary {
    pub member: u32,
    pub governing: &'static str,
    pub ratio: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BridgeResults {
    pub rows: Vec<BridgeRow>,
    pub members: Vec<BridgeMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl BridgeResults {
    pub fn n_ng(&self) -> usize {
        self.members.iter().filter(|m| m.ratio > 1.0).count()
    }
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.members.iter().map(|m| (m.member, m.ratio)).collect()
    }
    pub fn report_markdown(&self, data: &BridgeDesignData) -> String {
        let mut s = String::new();
        s.push_str("# Bridge design deepening — fatigue / stiffeners / crack width / bearings\n\n");
        s.push_str(&format!(
            "Fatigue members: {} · stiffener members: {} · crack members: {} · bearings: {} · NG members: {} · skipped: {}\n\n",
            data.fatigue.len(),
            data.stiffeners.len(),
            data.cracks.len(),
            data.bearings.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str(
            "## Members\n\n| Member | Governing check | Ratio | Result |\n|---|---|---|---|\n",
        );
        for m in &self.members {
            s.push_str(&format!(
                "| {} | {} | {:.3} | {} |\n",
                m.member,
                m.governing,
                m.ratio,
                if m.ratio <= 1.0 { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Check rows\n\n| Member/Node | End | Check | Basis | Demand | Capacity | Ratio | Combination | Result |\n|---|---|---|---|---|---|---|---|---|\n");
        for r in &self.rows {
            s.push_str(&format!(
                "| {}{} | {} | {} | {} | {:.4} | {:.4} | {:.3} | {} | {} |\n",
                if r.is_node { "N" } else { "" },
                r.member,
                r.end,
                r.label,
                r.clause,
                r.demand,
                r.capacity,
                r.ratio,
                r.combo,
                if r.ok() { "OK" } else { "**NG**" }
            ));
        }
        if !self.warnings.is_empty() {
            s.push_str("\n## Warnings\n\n");
            for w in &self.warnings {
                s.push_str(&format!("- {w}\n"));
            }
        }
        s.push_str(
            "\nNotes: every coefficient is partial (JTG D64 / GB 50017 / EN 1993-1-5/-1-9 / \
             JTG 3362 style analogues from secondary sources, GUI-editable); re-check against \
             the printed standards. Fatigue damage is Miner summation over the entered \
             histogram, or a constant-amplitude envelope range from the fatigue combinations \
             (max-min moment at the member ends / section modulus) when no histogram is \
             entered; rainflow counting of a stress history is available in the core \
             (residue as half cycles, partial). Stiffener inertia / spacing / outstand limits, \
             web shear buckling τ_cr = k_τ·c·E·(t_w/h_w)² capped at fy/√3 and patch loading \
             are simplified analogues. Deck crack width releases the staged deck tensile \
             stress into the longitudinal reinforcement over the effective tension area; \
             required deck reinforcement meets both the crack limit and the steel-stress \
             limit. Bearing sizing is pressure-based with a reaction-magnitude recommendation; \
             movement is temperature + shrinkage + creep over the expansion length. \
             Weld detail classification, bolt slip, bearing rotation / horizontal capacity, \
             joint waterproofing and fatigue of studs beyond the composite check are not modelled.\n",
        );
        s
    }
}

// ── Force extraction ─────────────────────────────────────────────────────

fn end_forces(
    r: &structural_analysis::FrameAnalysisResult3D,
    mi: usize,
    j_end: bool,
    axis: u8,
) -> Option<(f64, f64)> {
    let g = r.member_end_forces.get(mi)?;
    let (vy, vz, my, mz) = if j_end {
        (-g[7], -g[8], g[10], g[11])
    } else {
        (g[1], g[2], -g[4], -g[5])
    };
    Some(if axis == 2 {
        (-my * 1e3, vz)
    } else {
        (mz * 1e3, vy)
    })
}

fn select_combos<'a>(
    an: &'a AnalysisResult,
    ids: &[u32],
) -> Vec<&'a crate::app_state::ComboResult> {
    if ids.is_empty() {
        an.combinations.iter().collect()
    } else {
        an.combinations
            .iter()
            .filter(|c| ids.contains(&c.combination.0))
            .collect()
    }
}

const CLAUSE_FAT: &str = "JTG D64 / GB 50017 / EN 1993-1-9 style (partial)";
const CLAUSE_STF: &str = "JTG D64 / GB 50017 / EN 1993-1-5 style (partial)";
const CLAUSE_CRK: &str = "JTG 3362 style (partial)";
const CLAUSE_BRG: &str = "bearing/joint selection analogue (partial)";

/// Run the bridge design deepening checks.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<BridgeResults, String> {
    let data = &model.loads().bridge_design;
    data.validate()?;
    if data.fatigue.is_empty()
        && data.stiffeners.is_empty()
        && data.cracks.is_empty()
        && data.bearings.is_empty()
        && !data.deck_crack
    {
        return Err(trf!(
            "no bridge design assignments: assign fatigue / stiffener / crack members or bearings first",
            "没有桥梁设计分配：请先分配疲劳/加劲肋/裂缝构件或支座"
        ));
    }
    let coeff = data.coeff.to_crate();
    let mut out = BridgeResults::default();
    let member_index: HashMap<u32, usize> = model
        .members()
        .iter()
        .enumerate()
        .map(|(i, m)| (m.id.0, i))
        .collect();
    let fatigue_combos = select_combos(an, &data.combos_fatigue);
    let uls_combos = select_combos(an, &data.combos_uls);
    if fatigue_combos.is_empty() && !data.fatigue.is_empty() {
        out.warnings.push(trf!(
            "no fatigue combinations solved: envelope stress range is zero (histogram still checked)",
            "没有已求解的疲劳组合：包络应力幅为零（直方图仍验算）"
        ));
    }

    // Composite section helpers (modulus / geometry inheritance).
    let comp_data = &model.loads().composite;
    let comp_coeff = comp_data.coeff.to_crate();
    let composite_section_of = |member: u32| -> Option<(comp::CompositeSection, f64, usize)> {
        let a = comp_data.assign_for(member)?;
        let def = comp_data.sections.get(a.section)?;
        let (sec, beff) = def.to_section(&comp_coeff).ok()?;
        Some((sec, beff, a.section))
    };

    // ── Fatigue ──
    for p in &data.fatigue {
        if p.exclude {
            continue;
        }
        let Some(&mi) = member_index.get(&p.member) else {
            out.n_skipped += 1;
            out.warnings.push(trf!(
                "fatigue member {member} not in model, skipped",
                "疲劳构件 {member} 不在模型中，已跳过",
                member = p.member
            ));
            continue;
        };
        let w = if p.section_modulus > 0.0 {
            p.section_modulus
        } else if let Some((sec, _, _)) = composite_section_of(p.member) {
            comp::section_set(&sec, &comp_coeff)
                .short_term
                .w_steel_bottom
        } else {
            0.0
        };
        // Envelope moment range per end over fatigue combos (max-min,
        // including min side of interval combinations).
        for (j_end, end) in [(false, "i"), (true, "j")] {
            let (mut m_max, mut m_min, mut combo_name) = (f64::MIN, f64::MAX, String::new());
            for combo in &fatigue_combos {
                let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> =
                    match &combo.min {
                        Some(mn) => vec![
                            (&combo.result, format!("{} (max)", combo.name)),
                            (mn, format!("{} (min)", combo.name)),
                        ],
                        None => vec![(&combo.result, combo.name.clone())],
                    };
                for (r, name) in sides {
                    if let Some((m, _)) = end_forces(r, mi, j_end, data.axis) {
                        if m > m_max {
                            m_max = m;
                            combo_name = name.clone();
                        }
                        m_min = m_min.min(m);
                    }
                }
            }
            // Envelope range includes the zero baseline (zero-to-live
            // when a single fatigue combination is selected).
            let delta_m = if m_max > f64::MIN / 2.0 {
                (m_max.max(0.0) - m_min.min(0.0)).max(0.0)
            } else {
                0.0
            };
            let delta_sigma = if w > 0.0 {
                delta_m / w * p.stress_factor
            } else {
                0.0
            };
            if w <= 0.0 && p.histogram.is_empty() {
                out.warnings.push(trf!(
                    "fatigue member {member}: no section modulus (enter W or assign a composite section), envelope range zero",
                    "疲劳构件 {member}：无截面模量（输入 W 或分配组合截面），包络应力幅为零",
                    member = p.member
                ));
            }
            let bins: Vec<bd::FatigueBin> = if p.histogram.is_empty() {
                vec![bd::FatigueBin {
                    delta_sigma,
                    cycles: p.cycles,
                }]
            } else {
                p.histogram
                    .iter()
                    .map(|b| bd::FatigueBin {
                        delta_sigma: b[0] * p.stress_factor,
                        cycles: b[1],
                    })
                    .collect()
            };
            let dmg = bd::fatigue_damage(p.detail_category, &bins, 0.0, &coeff);
            out.rows.push(BridgeRow {
                member: p.member,
                is_node: false,
                end,
                label: "Fatigue damage (Miner)",
                clause: CLAUSE_FAT,
                ratio: dmg.ratio,
                demand: dmg.damage,
                capacity: coeff.fatigue_damage_limit,
                combo: combo_name,
                detail: vec![
                    ("detail_category_mpa", p.detail_category),
                    ("delta_sigma_envelope_mpa", delta_sigma),
                    ("equivalent_range_mpa", dmg.equivalent_range),
                    ("life_years", dmg.life_years),
                    ("cycles", p.cycles),
                ],
            });
        }
    }

    // ── Stiffeners ──
    for p in &data.stiffeners {
        if p.exclude {
            continue;
        }
        let Some(&mi) = member_index.get(&p.member) else {
            out.n_skipped += 1;
            continue;
        };
        let (mut hw, mut tw, mut fo, mut ft) = (
            p.web_height,
            p.web_thickness,
            p.flange_outstand,
            p.flange_thickness,
        );
        if let Some((sec, _, _)) = composite_section_of(p.member) {
            if hw <= 0.0 {
                hw = sec.web_height;
            }
            if tw <= 0.0 {
                tw = sec.web_thickness;
            }
            if fo <= 0.0 {
                fo = (sec.bottom_flange.width - sec.web_thickness) / 2.0;
            }
            if ft <= 0.0 {
                ft = sec.bottom_flange.thickness;
            }
        }
        if hw <= 0.0 || tw <= 0.0 {
            out.n_skipped += 1;
            out.warnings.push(trf!(
                "stiffener member {member}: web geometry missing (enter h_w/t_w or assign a composite section), skipped",
                "加劲肋构件 {member}：腹板几何缺失（输入 hw/tw 或分配组合截面），已跳过",
                member = p.member
            ));
            continue;
        }
        // Max |V| over ULS combos, both ends.
        let (mut v_max, mut combo_name) = (0.0_f64, String::new());
        for combo in &uls_combos {
            for j_end in [false, true] {
                if let Some((_, v)) = end_forces(&combo.result, mi, j_end, data.axis) {
                    if v.abs() > v_max {
                        v_max = v.abs();
                        combo_name = combo.name.clone();
                    }
                }
                if let Some(mn) = &combo.min {
                    if let Some((_, v)) = end_forces(mn, mi, j_end, data.axis) {
                        v_max = v_max.max(v.abs());
                    }
                }
            }
        }
        let chk = bd::stiffener_check(
            &bd::StiffenerInput {
                web_height: hw,
                web_thickness: tw,
                spacing: p.spacing,
                stiff_width: p.stiff_width,
                stiff_thickness: p.stiff_thickness,
                double_sided: p.double_sided,
                long_spacing: p.long_spacing,
                flange_outstand: fo,
                flange_thickness: ft,
                fy: p.fy,
                es: 206_000.0,
                shear_force: v_max,
                patch_force: p.patch_force_kn * 1000.0,
                bearing_length: p.bearing_length,
            },
            &coeff,
        );
        let rows: [(&'static str, f64, f64, f64); 7] = [
            (
                "Stiffener spacing",
                chk.spacing_ratio,
                p.spacing,
                chk.spacing_limit,
            ),
            (
                "Stiffener inertia",
                chk.inertia_ratio,
                chk.inertia_required,
                chk.inertia_provided,
            ),
            (
                "Stiffener outstand",
                chk.outstand_ratio,
                p.stiff_width / p.stiff_thickness.max(1e-9),
                0.0,
            ),
            (
                "Longitudinal stiffener spacing",
                chk.long_spacing_ratio,
                p.long_spacing,
                chk.long_spacing_limit,
            ),
            (
                "Flange outstand",
                chk.flange_outstand_ratio,
                fo / ft.max(1e-9),
                0.0,
            ),
            (
                "Web shear buckling",
                chk.shear_ratio,
                chk.tau_demand,
                chk.tau_cr,
            ),
            (
                "Patch loading",
                chk.patch_ratio,
                p.patch_force_kn * 1000.0,
                chk.patch_capacity,
            ),
        ];
        for (label, ratio, demand, capacity) in rows {
            if ratio == 0.0 && label != "Stiffener spacing" {
                continue;
            }
            out.rows.push(BridgeRow {
                member: p.member,
                is_node: false,
                end: "-",
                label,
                clause: CLAUSE_STF,
                ratio,
                demand,
                capacity,
                combo: combo_name.clone(),
                detail: vec![
                    ("web_slenderness", chk.web_slenderness),
                    ("k_tau", chk.k_tau),
                    ("tau_cr_mpa", chk.tau_cr),
                ],
            });
        }
    }

    // ── Manual crack width ──
    for p in &data.cracks {
        if p.exclude {
            continue;
        }
        if !member_index.contains_key(&p.member) {
            out.n_skipped += 1;
            continue;
        }
        let w = bd::crack_width(
            &bd::CrackInput {
                sigma_ss: p.sigma_ss,
                es: 200_000.0,
                cover: p.cover,
                bar_dia: p.bar_dia,
                rho_te: p.rho_te,
                ml_over_ms: p.ml_over_ms,
                plain: p.plain,
                tension_member: p.tension_member,
            },
            &coeff,
        );
        let limit = if p.limit > 0.0 {
            p.limit
        } else if p.plain {
            coeff.crack_limit_strand
        } else {
            coeff.crack_limit_rc
        };
        out.rows.push(BridgeRow {
            member: p.member,
            is_node: false,
            end: "-",
            label: "Crack width (PSC/RC)",
            clause: CLAUSE_CRK,
            ratio: w / limit.max(1e-9),
            demand: w,
            capacity: limit,
            combo: String::new(),
            detail: vec![("sigma_ss_mpa", p.sigma_ss), ("rho_te", p.rho_te)],
        });
    }

    // ── Composite deck crack (closes deck-tension NG honestly) ──
    if data.deck_crack && !comp_data.members.is_empty() {
        match composite_design::run(model, an) {
            Ok(comp_res) => {
                for e in &comp_res.ends {
                    let sigma_ct = (-e.total_stresses.deck_top)
                        .max(-e.total_stresses.deck_bottom)
                        .max(0.0);
                    let Some((sec, beff, sec_idx)) = composite_section_of(e.member) else {
                        continue;
                    };
                    let def = &comp_data.sections[sec_idx];
                    let provided = if data.deck_as_per_m > 0.0 {
                        data.deck_as_per_m
                    } else if beff > 0.0 {
                        def.rebar_area / beff * 1000.0
                    } else {
                        0.0
                    };
                    let chk = bd::deck_crack_check(
                        sigma_ct,
                        sec.deck_thickness,
                        provided,
                        data.deck_cover,
                        data.deck_bar_dia,
                        200_000.0,
                        false,
                        &coeff,
                    );
                    out.rows.push(BridgeRow {
                        member: e.member,
                        is_node: false,
                        end: e.end,
                        label: "Deck crack width",
                        clause: CLAUSE_CRK,
                        ratio: chk.ratio,
                        demand: chk.crack_width,
                        capacity: chk.crack_limit,
                        combo: String::new(),
                        detail: vec![
                            ("deck_tensile_stress_mpa", sigma_ct),
                            ("sigma_ss_mpa", chk.sigma_ss),
                            ("required_as_mm2_per_m", chk.required_as_per_m),
                            ("provided_as_mm2_per_m", provided),
                        ],
                    });
                }
            }
            Err(e) => out.warnings.push(trf!(
                "deck crack check skipped: composite run failed ({error})",
                "桥面板裂缝验算跳过：组合设计运行失败（{error}）",
                error = e
            )),
        }
    }

    // ── Bearings & joints ──
    let node_index: HashMap<u32, usize> = model
        .nodes()
        .iter()
        .enumerate()
        .map(|(i, n)| (n.id.0, i))
        .collect();
    for p in &data.bearings {
        if p.exclude {
            continue;
        }
        let reaction_kn = if p.reaction_override_kn > 0.0 {
            p.reaction_override_kn
        } else if let Some(&ni) = node_index.get(&p.node) {
            let mut r_max = 0.0_f64;
            for combo in &uls_combos {
                for res in std::iter::once(&combo.result).chain(combo.min.iter()) {
                    if let Some(&rz) = res.reactions.get(ni * 6 + 2) {
                        r_max = r_max.max(rz.abs());
                    }
                }
            }
            r_max / 1000.0
        } else {
            out.n_skipped += 1;
            out.warnings.push(trf!(
                "bearing node {node} not in model, skipped",
                "支座节点 {node} 不在模型中，已跳过",
                node = p.node
            ));
            continue;
        };
        let kind = match p.kind {
            0 => bd::BearingKind::LaminatedRubber,
            2 => bd::BearingKind::Spherical,
            _ => bd::BearingKind::Pot,
        };
        let chk = bd::bearing_check(kind, reaction_kn, p.provided_area, &coeff);
        out.rows.push(BridgeRow {
            member: p.node,
            is_node: true,
            end: "-",
            label: "Bearing pressure / sizing",
            clause: CLAUSE_BRG,
            ratio: chk.ratio,
            demand: chk.required_area,
            capacity: p.provided_area,
            combo: String::new(),
            detail: vec![
                ("reaction_kn", reaction_kn),
                ("required_side_mm", chk.required_side),
                (
                    "recommended_kind",
                    match chk.recommended {
                        bd::BearingKind::LaminatedRubber => 0.0,
                        bd::BearingKind::Pot => 1.0,
                        bd::BearingKind::Spherical => 2.0,
                    },
                ),
            ],
        });
        let mv = bd::movement(
            &bd::MovementInput {
                length: p.expansion_length_m * 1000.0,
                delta_t_rise: p.delta_t_rise,
                delta_t_fall: p.delta_t_fall,
                include_shrinkage_creep: p.include_shrinkage_creep,
            },
            &coeff,
        );
        out.rows.push(BridgeRow {
            member: p.node,
            is_node: true,
            end: "-",
            label: "Expansion joint gap",
            clause: CLAUSE_BRG,
            ratio: if p.provided_gap > 0.0 {
                mv.required_gap / p.provided_gap
            } else {
                0.0
            },
            demand: mv.required_gap,
            capacity: p.provided_gap,
            combo: String::new(),
            detail: vec![
                ("opening_mm", mv.opening),
                ("closing_mm", mv.closing),
                ("total_range_mm", mv.total_range),
            ],
        });
    }

    // Member summaries (bearing node rows excluded from ratio map).
    let mut by_member: HashMap<u32, BridgeMemberSummary> = HashMap::new();
    for r in &out.rows {
        if r.is_node {
            continue;
        }
        let e = by_member.entry(r.member).or_insert(BridgeMemberSummary {
            member: r.member,
            governing: r.label,
            ratio: r.ratio,
        });
        if r.ratio > e.ratio {
            e.ratio = r.ratio;
            e.governing = r.label;
        }
    }
    out.members = by_member.into_values().collect();
    out.members.sort_by_key(|m| m.member);
    Ok(out)
}

/// Demo model: composite demo girder + fatigue / stiffener / deck
/// crack / bearing assignments (steel girder fatigue demo included).
pub fn bridge_design_demo() -> EditModel {
    let mut m = composite_design::composite_demo();
    let member_ids: Vec<u32> = m.members().iter().map(|mm| mm.id.0).collect();
    let node_ids: Vec<u32> = m.nodes().iter().map(|n| n.id.0).collect();
    // Live combination id from composite data.
    let live_combo = m.loads().composite.combos_live.clone();
    let uls_combo = m.loads().composite.combos_uls.clone();
    m.edit_loads(|l| {
        l.bridge_design.combos_fatigue = live_combo;
        l.bridge_design.combos_uls = uls_combo;
        l.bridge_design.fatigue = member_ids
            .iter()
            .map(|&member| FatigueParam {
                member,
                detail_category: 90.0,
                detail_name: "welded flange splice 焊接翼缘拼接".into(),
                cycles: 2.0e6,
                ..Default::default()
            })
            .collect();
        l.bridge_design.stiffeners = member_ids
            .iter()
            .map(|&member| StiffenerParam {
                member,
                spacing: 1400.0,
                stiff_width: 140.0,
                stiff_thickness: 12.0,
                patch_force_kn: if member == member_ids[0] { 800.0 } else { 0.0 },
                ..Default::default()
            })
            .collect();
        l.bridge_design.bearings = vec![
            BearingParam {
                node: node_ids[0],
                kind: 1,
                provided_area: 400.0 * 400.0,
                provided_gap: 80.0,
                ..Default::default()
            },
            BearingParam {
                node: *node_ids.last().unwrap(),
                kind: 1,
                provided_area: 400.0 * 400.0,
                provided_gap: 80.0,
                ..Default::default()
            },
        ];
        l.bridge_design.deck_crack = true;
    })
    .unwrap();
    let _ = MemberId(0);
    m
}

#[cfg(test)]
#[path = "bridge_design_tests.rs"]
mod tests;
