//! Civil NX *Design › Seismic Design* to GB 50011-2010 (2016 partial
//! revision noted) — seismic round, 2026-12.
//!
//! [`SeismicData`] (saved in `LoadsData::seismic`) holds the seismic
//! parameters (intensity / site class / group / system), the editable
//! code coefficients (all **partial**, secondary-source values — see
//! [`design_codes::gb50011`]) and per-member overrides.  [`run`]
//! computes, from the solved combinations:
//!
//! - global checks: inter-storey drift angle per storey/direction
//!   (elastic limit; elastoplastic rare-earthquake check against a
//!   user-entered demand drift, e.g. from pushover), minimum seismic
//!   shear coefficient （剪重比） from base reactions vs total weight,
//!   torsion-irregularity indicator (max/mean storey displacement
//!   ratio, reported, limit editable in the GUI notes — partial);
//! - RC members: axial compression ratio, capacity-design adjusted
//!   design forces （强柱弱梁 ηc·M, 强剪弱弯 ηvc/ηvb·V — adjusted values
//!   reported for use in the GB 50010 check), joint-core shear at
//!   beam–column nodes, detailing (stirrup spacing/diameter/volume
//!   ratio, longitudinal ratio limits, beam compression-zone ratio ξ
//!   estimate, wall boundary-element flag);
//! - steel members: slenderness and plate width–thickness limits.
//!
//! Member role (beam/column) is auto-classified by orientation and can
//! be overridden per member.  Reinforcement data comes from the
//! GB 50010 concrete design parameters (defaults resolved the same
//! way), so the two rounds share one input set.

use std::collections::HashMap;

use design_codes::gb50011::{self as gb, Coefficients, Intensity, SiteClass, System};
use design_codes::materials::MaterialType;
use nx_i18n::trf;
use serde::{Deserialize, Serialize};

use crate::app_state::AnalysisResult;
use crate::concrete_design;
use crate::edit_model::{EditMember, EditModel};
use crate::properties::{SectionShape, UserShape};

// ── Coefficient mirror (serde) ───────────────────────────────────────────

macro_rules! coeff_mirror {
    ([$($f:ident),* $(,)?]) => {
        /// Serde mirror of [`Coefficients`] (code defaults).
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct SeismicCoeffMirror { $(pub $f: f64,)* }
        impl Default for SeismicCoeffMirror {
            fn default() -> Self { Self::from(Coefficients::default()) }
        }
        impl From<Coefficients> for SeismicCoeffMirror {
            fn from(c: Coefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl SeismicCoeffMirror {
            pub fn to_crate(&self) -> Coefficients {
                Coefficients { $($f: self.$f,)* }
            }
            /// `(key, value)` mutable access for the GUI grid.
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!([
    alpha_max_freq_6,
    alpha_max_freq_7,
    alpha_max_freq_7_15,
    alpha_max_freq_8,
    alpha_max_freq_8_30,
    alpha_max_freq_9,
    alpha_max_rare_6,
    alpha_max_rare_7,
    alpha_max_rare_7_15,
    alpha_max_rare_8,
    alpha_max_rare_8_30,
    alpha_max_rare_9,
    tg_rare_add,
    zeta_rc,
    zeta_steel_low,
    zeta_steel_high,
    zeta_steel_storeys,
    drift_el_frame,
    drift_el_frame_wall,
    drift_el_wall,
    drift_el_frame_supported,
    drift_el_steel,
    drift_ep_frame,
    drift_ep_frame_wall,
    drift_ep_wall,
    drift_ep_frame_supported,
    drift_ep_steel,
    shear_coeff_7,
    shear_coeff_7_15,
    shear_coeff_8,
    shear_coeff_8_30,
    shear_coeff_9,
    shear_coeff_long_factor,
    shear_coeff_long_period,
    axial_ratio_col_g1,
    axial_ratio_col_g2,
    axial_ratio_col_g3,
    axial_ratio_col_g4,
    axial_ratio_wall_g1_9,
    axial_ratio_wall_g1,
    axial_ratio_wall_g23,
    eta_c_g1,
    eta_c_g2,
    eta_c_g3,
    eta_c_g4,
    eta_vc_g1,
    eta_vc_g2,
    eta_vc_g3,
    eta_vc_g4,
    eta_vb_g1,
    eta_vb_g2,
    eta_vb_g3,
    eta_vb_g4,
    eta_jb_g1,
    eta_jb_g2,
    eta_jb_g3,
    eta_jb_g4,
    joint_core_k,
    gamma_re_shear,
    beam_rho_max,
    beam_xi_g1,
    beam_xi_g23,
    col_rho_min_g1,
    col_rho_min_g2,
    col_rho_min_g3,
    col_rho_min_g4,
    col_rho_min_corner_add,
    col_rho_max,
    beam_rho_min_support,
    beam_rho_min_midspan,
    steel_col_slenderness,
    steel_brace_slenderness,
    steel_beam_flange_k_g1,
    steel_beam_flange_k_g2,
    steel_beam_flange_k_g3,
    steel_beam_flange_k_g4,
    steel_col_flange_k_g1,
    steel_col_flange_k_g2,
    steel_col_flange_k_g3,
    steel_col_flange_k_g4,
    steel_beam_web_k_g1,
    steel_beam_web_k_g2,
    steel_beam_web_k_g3,
    steel_beam_web_k_g4,
    steel_col_web_k,
    grade_height_frame,
    grade_height_frame_wall,
    grade_height_wall,
    grade_height_frame_core,
]);

// ── Input data ───────────────────────────────────────────────────────────

/// Per-member seismic overrides.  `role`: 0 auto, 1 beam, 2 column,
/// 3 wall, 4 brace.  Zero numeric fields inherit.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeismicMemberParam {
    pub member: u32,
    pub role: u8,
    pub corner: bool,
    pub exclude: bool,
    /// Steel fy override (MPa); 0 = from material.
    pub fy: f64,
    /// Effective-length factor for steel slenderness; 0 = 1.0.
    pub k_factor: f64,
}

impl Default for SeismicMemberParam {
    fn default() -> Self {
        SeismicMemberParam {
            member: 0,
            role: 0,
            corner: false,
            exclude: false,
            fy: 0.0,
            k_factor: 0.0,
        }
    }
}

/// Seismic design input (persisted in the project file).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeismicData {
    pub coeff: SeismicCoeffMirror,
    /// Index into [`Intensity::all`].
    pub intensity: usize,
    /// Index into [`SiteClass::all`].
    pub site: usize,
    /// Design earthquake group 1/2/3.
    pub group: u8,
    /// Index into [`System::all`].
    pub system: usize,
    /// Building height override (m); 0 = from model nodes.
    pub height: f64,
    /// Seismic grade override 1..4; 0 = auto by system/intensity/height.
    pub grade: u8,
    /// Combination ids for the seismic checks; empty = all combinations.
    pub combos: Vec<u32>,
    /// Fundamental period override (s) for the shear-coefficient
    /// long-period reduction; 0 = 1.0 s assumed (noted in report).
    pub period: f64,
    /// Rare-earthquake elastoplastic drift demand (rad, e.g. from
    /// pushover); 0 = not checked.
    pub rare_drift_demand: f64,
    /// Torsion irregularity limit (max/mean displacement ratio);
    /// reported indicator only (partial).
    pub torsion_limit: f64,
    pub members: Vec<SeismicMemberParam>,
}

impl Default for SeismicData {
    fn default() -> Self {
        SeismicData {
            coeff: SeismicCoeffMirror::default(),
            intensity: 1, // 7度 0.10g
            site: 2,      // II
            group: 2,
            system: 0, // frame
            height: 0.0,
            grade: 0,
            combos: Vec::new(),
            period: 0.0,
            rare_drift_demand: 0.0,
            torsion_limit: 1.2,
            members: Vec::new(),
        }
    }
}

impl SeismicData {
    pub fn is_default(&self) -> bool {
        *self == SeismicData::default()
    }
    pub fn intensity(&self) -> Intensity {
        Intensity::from_index(self.intensity)
    }
    pub fn site(&self) -> SiteClass {
        SiteClass::from_index(self.site)
    }
    pub fn system(&self) -> System {
        System::from_index(self.system)
    }
    pub fn param_for(&self, member: u32) -> SeismicMemberParam {
        self.members
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(SeismicMemberParam {
                member,
                ..Default::default()
            })
    }
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=3).contains(&self.group) {
            return Err(trf!(
                "design earthquake group must be 1, 2 or 3",
                "设计地震分组必须为 1、2 或 3"
            ));
        }
        if self.grade > 4 {
            return Err(trf!(
                "seismic grade override must be 0 (auto) or 1..4",
                "抗震等级覆盖必须为 0（自动）或 1..4"
            ));
        }
        Ok(())
    }
}

// ── Results ──────────────────────────────────────────────────────────────

/// One check row (global rows use member = 0).
#[derive(Debug, Clone, PartialEq)]
pub struct SeismicRow {
    pub member: u32,
    pub label: &'static str,
    pub clause: &'static str,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub detail: Vec<(&'static str, f64)>,
}

impl SeismicRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

/// Per-member summary.
#[derive(Debug, Clone, PartialEq)]
pub struct SeismicMemberSummary {
    pub member: u32,
    pub role: &'static str,
    pub material: String,
    pub governing: &'static str,
    pub ratio: f64,
    /// Capacity-design adjusted design forces (N, N·m): ηc·M / ηv·V.
    pub adj_moment: f64,
    pub adj_shear: f64,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SeismicResults {
    pub rows: Vec<SeismicRow>,
    pub global_rows: Vec<SeismicRow>,
    pub members: Vec<SeismicMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
    // Resolved parameters (for GUI/report header).
    pub grade: u8,
    pub height: f64,
    pub storeys: usize,
    pub alpha_max_freq: f64,
    pub alpha_max_rare: f64,
    pub tg_freq: f64,
    pub tg_rare: f64,
    pub zeta: f64,
}

impl SeismicResults {
    pub fn n_ng(&self) -> usize {
        self.members.iter().filter(|m| m.ratio > 1.0).count()
            + self.global_rows.iter().filter(|r| r.ratio > 1.0).count()
    }
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.members.iter().map(|m| (m.member, m.ratio)).collect()
    }
    pub fn report_markdown(&self, data: &SeismicData) -> String {
        let mut s = String::new();
        s.push_str("# Seismic design check — GB 50011-2010 (2016 partial revision noted)\n\n");
        s.push_str(&format!(
            "Intensity {} · site {} · group {} · grade {} · height {:.1} m · {} storeys · \
             αmax frequent {:.3} / rare {:.3} · Tg {:.2} / {:.2} s · ζ {:.3}\n\n",
            data.intensity().label(),
            data.site().label(),
            data.group,
            self.grade,
            self.height,
            self.storeys,
            self.alpha_max_freq,
            self.alpha_max_rare,
            self.tg_freq,
            self.tg_rare,
            self.zeta
        ));
        s.push_str(&format!(
            "Members checked: {} · NG (members + global): {} · skipped: {}\n\n",
            self.members.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str("## Global checks\n\n| Check | Clause | Demand | Capacity/limit | Ratio | Combination | Result |\n|---|---|---|---|---|---|---|\n");
        for r in &self.global_rows {
            s.push_str(&format!(
                "| {} | {} | {:.5} | {:.5} | {:.3} | {} | {} |\n",
                r.label,
                r.clause,
                r.demand,
                r.capacity,
                r.ratio,
                r.combo,
                if r.ok() { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Members\n\n| Member | Role | Material | Governing check | Ratio | η-adjusted M (kN·m) | η-adjusted V (kN) | Result |\n|---|---|---|---|---|---|---|---|\n");
        for m in &self.members {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {:.3} | {:.1} | {:.1} | {} |\n",
                m.member,
                m.role,
                m.material,
                m.governing,
                m.ratio,
                m.adj_moment / 1e3,
                m.adj_shear / 1e3,
                if m.ratio <= 1.0 { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Governing rows per check\n\n| Member | Check | Clause | Demand | Capacity | Ratio | Combination |\n|---|---|---|---|---|---|---|\n");
        for r in &self.rows {
            s.push_str(&format!(
                "| {} | {} | {} | {:.4} | {:.4} | {:.3} | {} |\n",
                r.member, r.label, r.clause, r.demand, r.capacity, r.ratio, r.combo
            ));
        }
        if !self.warnings.is_empty() {
            s.push_str("\n## Warnings\n\n");
            for w in &self.warnings {
                s.push_str(&format!("- {w}\n"));
            }
        }
        s.push_str(
            "\nNotes: all GB 50011 table values are partial (secondary sources) and GUI-editable; \
             re-check against the printed standard. Capacity-design adjusted forces (ηc·M, ηv·V) \
             are reported for the GB 50010 member check; joint-core shear uses a simplified \
             capacity (stirrup/axial credit not modelled). Performance-based design, isolation/\
             damping devices, masonry/timber seismic, foundation seismic and liquefaction are \
             not modelled.\n",
        );
        s
    }
}

// ── Helpers ──────────────────────────────────────────────────────────────

fn levels(model: &EditModel) -> Vec<(f64, Vec<usize>)> {
    // Round 3: defined storeys drive the drift / shear-weight levels;
    // without them, fall back to elevation grouping.
    if let Some(lv) = model.loads().storey.drift_levels(model) {
        return lv;
    }
    let mut out: Vec<(f64, Vec<usize>)> = Vec::new();
    for (i, n) in model.nodes().iter().enumerate() {
        if let Some(l) = out.iter_mut().find(|(z, _)| (z - n.z).abs() < 0.01) {
            l.1.push(i);
        } else {
            out.push((n.z, vec![i]));
        }
    }
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

/// Member role by orientation: near-vertical = column, else beam.
fn auto_role(model: &EditModel, m: &EditMember) -> u8 {
    let (Some(ni), Some(nj)) = (model.node(m.node_i), model.node(m.node_j)) else {
        return 1;
    };
    let dz = (nj.z - ni.z).abs();
    let dh = (nj.x - ni.x).hypot(nj.y - ni.y);
    if dz > 2.0 * dh {
        2
    } else if dh > 2.0 * dz {
        1
    } else {
        4 // diagonal → brace
    }
}

fn role_label(role: u8) -> &'static str {
    match role {
        1 => "beam",
        2 => "column",
        3 => "wall",
        4 => "brace",
        _ => "member",
    }
}

/// Governing end forces over the selected combinations:
/// (max compression N>0, max |M| N·m, max |V| N, combo label).
fn governing_forces(
    combos: &[&crate::app_state::ComboResult],
    mi: usize,
) -> (f64, f64, f64, String) {
    let (mut n_c, mut m_max, mut v_max, mut label) = (0.0f64, 0.0f64, 0.0f64, String::new());
    for combo in combos {
        let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> = match &combo.min {
            Some(mn) => vec![
                (&combo.result, format!("{} (max)", combo.name)),
                (mn, format!("{} (min)", combo.name)),
            ],
            None => vec![(&combo.result, combo.name.clone())],
        };
        for (r, name) in sides {
            if mi >= r.member_end_forces.len() {
                continue;
            }
            let g = r.member_end_forces[mi];
            // Axial: tension positive in the solver convention used by
            // the concrete round (n = -g[0]); compression = g[0] side.
            let comp = g[0].max(-g[6]);
            let mom = g[4].abs().max(g[10].abs()).max(g[5].abs()).max(g[11].abs());
            let shr = g[1].abs().max(g[7].abs()).max(g[2].abs()).max(g[8].abs());
            if (comp > n_c || mom > m_max || shr > v_max) && comp >= n_c && mom >= m_max {
                label = name;
            }
            n_c = n_c.max(comp);
            m_max = m_max.max(mom);
            v_max = v_max.max(shr);
        }
    }
    (n_c, m_max, v_max, label)
}

// ── Run ──────────────────────────────────────────────────────────────────

/// Run the seismic design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<SeismicResults, String> {
    let data = &model.loads().seismic;
    data.validate()?;
    let c = data.coeff.to_crate();
    let combos: Vec<_> = an
        .combinations
        .iter()
        .filter(|x| data.combos.is_empty() || data.combos.contains(&x.combination.0))
        .collect();
    if combos.is_empty() {
        return Err(trf!(
            "no design combinations: define load combinations first",
            "没有设计组合：请先定义荷载组合"
        ));
    }
    let lv = levels(model);
    let z0 = lv.first().map(|l| l.0).unwrap_or(0.0);
    let z_top = lv.last().map(|l| l.0).unwrap_or(0.0);
    let height = if data.height > 0.0 {
        data.height
    } else {
        (z_top - z0).max(0.0)
    };
    let storeys = lv.len().saturating_sub(1);
    let grade = if data.grade > 0 {
        data.grade
    } else {
        gb::seismic_grade(&c, data.system(), data.intensity(), height)
    };
    let mut out = SeismicResults {
        grade,
        height,
        storeys,
        alpha_max_freq: gb::alpha_max(&c, data.intensity(), false),
        alpha_max_rare: gb::alpha_max(&c, data.intensity(), true),
        tg_freq: gb::tg(&c, data.site(), data.group, false),
        tg_rare: gb::tg(&c, data.site(), data.group, true),
        zeta: gb::damping(&c, data.system(), storeys),
        ..Default::default()
    };

    // ── Global: drift + torsion indicator + shear coefficient ──
    let drift_lim = gb::drift_limit(&c, data.system(), false);
    let period = if data.period > 0.0 { data.period } else { 1.0 };
    if data.period <= 0.0 {
        out.warnings.push(
            "fundamental period not entered: 1.0 s assumed for the shear-coefficient check"
                .to_string(),
        );
    }
    let total_weight = crate::analysis_round::nodal_masses(model)
        .map(|ms| ms.iter().sum::<f64>() * crate::edit_model::GRAVITY)
        .unwrap_or(0.0);
    for combo in &combos {
        let r = &combo.result;
        // Mean horizontal displacement per level.
        let mean_disp: Vec<(f64, f64, f64, f64)> = lv
            .iter()
            .map(|(z, nodes)| {
                let (mut sx, mut sy, mut mx) = (0.0, 0.0, 0.0f64);
                for &ni in nodes {
                    let ux = r.displacements.get(ni * 6).copied().unwrap_or(0.0);
                    let uy = r.displacements.get(ni * 6 + 1).copied().unwrap_or(0.0);
                    sx += ux;
                    sy += uy;
                    mx = mx.max(ux.abs()).max(uy.abs());
                }
                let n = nodes.len().max(1) as f64;
                (*z, sx / n, sy / n, mx)
            })
            .collect();
        for w in mean_disp.windows(2) {
            let h = (w[1].0 - w[0].0).abs();
            if h < 1e-6 {
                continue;
            }
            for (dir, d) in [
                ("X", (w[1].1 - w[0].1).abs()),
                ("Y", (w[1].2 - w[0].2).abs()),
            ] {
                let drift = d / h;
                let label = if dir == "X" {
                    "Inter-storey drift X"
                } else {
                    "Inter-storey drift Y"
                };
                push_global(
                    &mut out,
                    SeismicRow {
                        member: 0,
                        label,
                        clause: "GB 50011 Table 5.5.1 (partial)",
                        ratio: drift / drift_lim,
                        demand: drift,
                        capacity: drift_lim,
                        combo: combo.name.clone(),
                        detail: vec![("storey_top_z", w[1].0), ("storey_h", h)],
                    },
                );
            }
            // Torsion indicator at the upper level: max/mean |u|.
            let mean_abs = w[1].1.abs().max(w[1].2.abs());
            if mean_abs > 1e-9 {
                let ratio_t = w[1].3 / mean_abs;
                push_global(
                    &mut out,
                    SeismicRow {
                        member: 0,
                        label: "Torsion irregularity indicator",
                        clause: "GB 50011 §3.4 (partial, indicator)",
                        ratio: ratio_t / data.torsion_limit.max(1.0),
                        demand: ratio_t,
                        capacity: data.torsion_limit,
                        combo: combo.name.clone(),
                        detail: vec![("level_z", w[1].0)],
                    },
                );
            }
        }
        // Shear coefficient: base shear / total weight.
        let (mut rx, mut ry) = (0.0, 0.0);
        for ni in 0..model.nodes().len() {
            rx += r.reactions.get(ni * 6).copied().unwrap_or(0.0);
            ry += r.reactions.get(ni * 6 + 1).copied().unwrap_or(0.0);
        }
        let base_shear = rx.abs().max(ry.abs());
        if total_weight > 0.0 {
            let coeff = base_shear / total_weight;
            let min_c = gb::min_shear_coeff(&c, data.intensity(), period);
            if min_c > 0.0 {
                push_global(
                    &mut out,
                    SeismicRow {
                        member: 0,
                        label: "Minimum seismic shear coefficient",
                        clause: "GB 50011 Table 5.2.5 (partial)",
                        ratio: min_c / coeff.max(1e-12),
                        demand: coeff,
                        capacity: min_c,
                        combo: combo.name.clone(),
                        detail: vec![("base_shear_N", base_shear), ("weight_N", total_weight)],
                    },
                );
            }
        }
    }
    if total_weight <= 0.0 {
        out.warnings
            .push("total weight is zero (no masses): shear-coefficient check skipped".to_string());
    }
    // Rare-earthquake elastoplastic drift (demand input, e.g. pushover).
    if data.rare_drift_demand > 0.0 {
        let lim = gb::drift_limit(&c, data.system(), true);
        push_global(
            &mut out,
            SeismicRow {
                member: 0,
                label: "Elastoplastic drift (rare earthquake)",
                clause: "GB 50011 Table 5.5.5 (partial)",
                ratio: data.rare_drift_demand / lim,
                demand: data.rare_drift_demand,
                capacity: lim,
                combo: "input".to_string(),
                detail: vec![],
            },
        );
    }

    // ── Members ──
    let concrete = &model.loads().concrete;
    for (mi, m) in model.members().iter().enumerate() {
        let par = data.param_for(m.id.0);
        if par.exclude {
            out.n_skipped += 1;
            continue;
        }
        let role = if par.role > 0 {
            par.role
        } else {
            auto_role(model, m)
        };
        let (n_c, m_max, v_max, combo_label) = governing_forces(&combos, mi);
        let mat_kind = m.material.and_then(|id| model.material(id)).map(|x| x.kind);
        let mut rows: Vec<SeismicRow> = Vec::new();
        let mut warnings: Vec<String> = Vec::new();
        let (adj_m, adj_v, material_name) = match mat_kind {
            Some(MaterialType::Concrete) => {
                let cpar = concrete.param_for(m.id.0);
                let Some(sec) = concrete_design::section_of(model, m, &cpar) else {
                    out.n_skipped += 1;
                    continue;
                };
                let Some(res) = concrete_design::resolve_materials(model, concrete, m, &cpar)
                else {
                    out.n_skipped += 1;
                    continue;
                };
                let par_rc = concrete_design::member_params(
                    concrete,
                    &cpar,
                    &sec,
                    model.member_length(m.id).unwrap_or(0.0),
                );
                let b_m = sec.b / 1e3;
                let h_m = sec.h / 1e3;
                let area = b_m * h_m;
                // Axial compression ratio (columns / walls).
                if role == 2 || role == 3 {
                    let mu = gb::axial_ratio(n_c, res.mat.fc * 1e6, area);
                    let lim = gb::axial_ratio_limit(&c, grade, role == 3, data.intensity());
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Axial compression ratio",
                        clause: "GB 50011 Table 6.3.6/6.4.2 (partial)",
                        ratio: mu / lim,
                        demand: mu,
                        capacity: lim,
                        combo: combo_label.clone(),
                        detail: vec![("N_kN", n_c / 1e3), ("fc_MPa", res.mat.fc)],
                    });
                    if role == 3 && gb::wall_boundary_required(grade, data.intensity()) {
                        warnings.push(
                            "wall boundary elements required (flag only, design not modelled)"
                                .to_string(),
                        );
                    }
                }
                // Detailing: stirrup spacing / diameter.
                let stir_dia = if cpar.stirrup_dia > 0.0 {
                    cpar.stirrup_dia
                } else {
                    concrete.stirrup_dia
                };
                let stir_spacing = if cpar.stirrup_spacing > 0.0 {
                    cpar.stirrup_spacing
                } else {
                    concrete.stirrup_spacing
                };
                let legs = if cpar.stirrup_legs > 0 {
                    cpar.stirrup_legs
                } else {
                    concrete.stirrup_legs
                } as f64;
                let bar_dia = if cpar.bar_dia > 0.0 {
                    cpar.bar_dia
                } else {
                    concrete.bar_dia
                };
                let lims = if role == 2 || role == 3 {
                    gb::column_stirrup_limits(grade)
                } else {
                    gb::beam_stirrup_limits(grade)
                };
                let mut spacing_max = (lims.spacing_d_mult * bar_dia).min(lims.spacing_cap_mm);
                if role == 1 {
                    spacing_max = spacing_max.min(sec.h / 4.0);
                }
                rows.push(SeismicRow {
                    member: m.id.0,
                    label: "Stirrup spacing (densified zone)",
                    clause: "GB 50011 Table 6.3.2-2/6.3.7 (partial)",
                    ratio: stir_spacing / spacing_max.max(1.0),
                    demand: stir_spacing,
                    capacity: spacing_max,
                    combo: combo_label.clone(),
                    detail: vec![],
                });
                rows.push(SeismicRow {
                    member: m.id.0,
                    label: "Stirrup diameter",
                    clause: "GB 50011 Table 6.3.2-2/6.3.7 (partial)",
                    ratio: lims.dia_min_mm / stir_dia.max(1.0),
                    demand: stir_dia,
                    capacity: lims.dia_min_mm,
                    combo: combo_label.clone(),
                    detail: vec![],
                });
                // Stirrup volumetric ratio (columns): ρv ≈ legs·Ast1·
                // core perimeter / (spacing · core area), rectangular
                // hoop approximation (partial).
                if role == 2 {
                    let cover = if cpar.cover > 0.0 {
                        cpar.cover
                    } else {
                        concrete.cover
                    };
                    let bc = (sec.b - 2.0 * cover).max(1.0);
                    let hc = (sec.h - 2.0 * cover).max(1.0);
                    let ast1 = std::f64::consts::PI * stir_dia * stir_dia / 4.0;
                    let rho_v = legs * ast1 * (bc + hc) / (stir_spacing.max(1.0) * bc * hc);
                    let mu = gb::axial_ratio(n_c, res.mat.fc * 1e6, area);
                    let rho_min = gb::stirrup_volumetric_min(grade, mu, res.mat.fc, res.mat.fyv);
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Stirrup volumetric ratio",
                        clause: "GB 50011 Table 6.3.9 (partial)",
                        ratio: rho_min / rho_v.max(1e-9),
                        demand: rho_v,
                        capacity: rho_min,
                        combo: combo_label.clone(),
                        detail: vec![("axial_ratio", mu)],
                    });
                }
                // Longitudinal ratio limits.
                let h0 = (sec.h - par_rc.a_s).max(1.0);
                if role == 1 {
                    let rho = par_rc.as_bot.max(par_rc.as_top) / (sec.b * h0);
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Beam longitudinal ratio (max)",
                        clause: "GB 50011 §6.3.3 (partial)",
                        ratio: rho / c.beam_rho_max,
                        demand: rho,
                        capacity: c.beam_rho_max,
                        combo: combo_label.clone(),
                        detail: vec![],
                    });
                    let rho_min = c.beam_rho_min_support;
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Beam longitudinal ratio (min)",
                        clause: "GB 50011 Table 6.3.2-1 (partial)",
                        ratio: rho_min / rho.max(1e-9),
                        demand: rho,
                        capacity: rho_min,
                        combo: combo_label.clone(),
                        detail: vec![],
                    });
                    // Compression-zone height ratio estimate ξ ≈
                    // fy·As/(α1·fc·b·h0), α1=1.0 (partial).
                    let xi =
                        res.mat.fy * par_rc.as_bot.max(par_rc.as_top) / (res.mat.fc * sec.b * h0);
                    let xi_lim = gb::beam_xi_limit(&c, grade);
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Beam compression-zone height ratio",
                        clause: "GB 50011 §6.3.3 (partial, estimate)",
                        ratio: xi / xi_lim,
                        demand: xi,
                        capacity: xi_lim,
                        combo: combo_label.clone(),
                        detail: vec![],
                    });
                } else if role == 2 {
                    // Total longitudinal steel approximated as
                    // 2·max(As, As') (symmetric layout assumption).
                    let rho = 2.0 * par_rc.as_bot.max(par_rc.as_top) / (sec.b * sec.h);
                    let rho_min = gb::column_rho_min(&c, grade, par.corner);
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Column longitudinal ratio (min)",
                        clause: "GB 50011 Table 6.3.7-1 (partial)",
                        ratio: rho_min / rho.max(1e-9),
                        demand: rho,
                        capacity: rho_min,
                        combo: combo_label.clone(),
                        detail: vec![],
                    });
                    rows.push(SeismicRow {
                        member: m.id.0,
                        label: "Column longitudinal ratio (max)",
                        clause: "GB 50011 §6.3.7 (partial)",
                        ratio: rho / c.col_rho_max,
                        demand: rho,
                        capacity: c.col_rho_max,
                        combo: combo_label.clone(),
                        detail: vec![],
                    });
                }
                let adj_m = if role == 2 {
                    gb::eta_c(&c, grade) * m_max
                } else {
                    m_max
                };
                let adj_v = if role == 2 {
                    gb::eta_vc(&c, grade) * v_max
                } else if role == 1 {
                    gb::eta_vb(&c, grade) * v_max
                } else {
                    v_max
                };
                (adj_m, adj_v, res.concrete)
            }
            Some(MaterialType::Steel) => {
                let fy = if par.fy > 0.0 {
                    par.fy
                } else {
                    m.material
                        .and_then(|id| model.material(id))
                        .map(|x| x.strength / 1e6)
                        .unwrap_or(355.0)
                };
                let len = model.member_length(m.id).unwrap_or(0.0);
                let k = if par.k_factor > 0.0 {
                    par.k_factor
                } else {
                    1.0
                };
                let sp = m.section_id.and_then(|id| model.section_prop(id));
                if let Some(sp) = sp {
                    let v = sp.values;
                    if v.area > 0.0 {
                        let i_min = (v.iy.min(v.iz) / v.area).sqrt();
                        if i_min > 0.0 && len > 0.0 {
                            let lambda = k * len / i_min;
                            let lim = if role == 4 {
                                c.steel_brace_slenderness
                            } else {
                                c.steel_col_slenderness
                            };
                            rows.push(SeismicRow {
                                member: m.id.0,
                                label: "Steel slenderness",
                                clause: "GB 50011 §8.3 (partial)",
                                ratio: lambda / lim,
                                demand: lambda,
                                capacity: lim,
                                combo: combo_label.clone(),
                                detail: vec![("fy_MPa", fy)],
                            });
                        }
                    }
                    if let SectionShape::User(UserShape::I { h, b, tw, tf }) = sp.shape {
                        let flange_bt = (b / 2.0) / tf.max(1e-6);
                        let k_f = if role == 2 {
                            gb::steel_col_flange_k(&c, grade)
                        } else {
                            gb::steel_beam_flange_k(&c, grade)
                        };
                        let lim_f = gb::plate_limit(k_f, fy);
                        rows.push(SeismicRow {
                            member: m.id.0,
                            label: "Steel flange width-thickness",
                            clause: "GB 50011 Table 8.3.2 (partial)",
                            ratio: flange_bt / lim_f,
                            demand: flange_bt,
                            capacity: lim_f,
                            combo: combo_label.clone(),
                            detail: vec![("fy_MPa", fy)],
                        });
                        let web_ht = (h - 2.0 * tf).max(0.0) / tw.max(1e-6);
                        let k_w = if role == 2 {
                            c.steel_col_web_k
                        } else {
                            gb::steel_beam_web_k(&c, grade)
                        };
                        let lim_w = gb::plate_limit(k_w, fy);
                        rows.push(SeismicRow {
                            member: m.id.0,
                            label: "Steel web height-thickness",
                            clause: "GB 50011 Table 8.3.2 (partial)",
                            ratio: web_ht / lim_w,
                            demand: web_ht,
                            capacity: lim_w,
                            combo: combo_label.clone(),
                            detail: vec![("fy_MPa", fy)],
                        });
                    } else {
                        warnings.push(
                            "steel plate width-thickness needs an I-section shape (skipped)"
                                .to_string(),
                        );
                    }
                }
                (m_max, v_max, format!("steel fy={fy:.0}"))
            }
            _ => {
                out.n_skipped += 1;
                continue;
            }
        };
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .map(|r| (r.label, r.ratio))
            .unwrap_or(("—", 0.0));
        out.rows.extend(rows);
        out.members.push(SeismicMemberSummary {
            member: m.id.0,
            role: role_label(role),
            material: material_name,
            governing: governing.0,
            ratio: governing.1,
            adj_moment: adj_m,
            adj_shear: adj_v,
            warnings,
        });
    }

    // ── Joint core shear at beam–column nodes (RC) ──
    let eta_jb = gb::eta_jb(&c, grade);
    for node in model.nodes() {
        let connected: Vec<(usize, &EditMember)> = model
            .members()
            .iter()
            .enumerate()
            .filter(|(_, m)| m.node_i == node.id || m.node_j == node.id)
            .collect();
        let mut col: Option<&EditMember> = None;
        let mut beam_moment_sum = 0.0;
        let mut beam_h = 0.0f64;
        for (mi, m) in &connected {
            let par = data.param_for(m.id.0);
            let role = if par.role > 0 {
                par.role
            } else {
                auto_role(model, m)
            };
            let is_concrete = m
                .material
                .and_then(|id| model.material(id))
                .is_some_and(|x| x.kind == MaterialType::Concrete);
            if !is_concrete {
                continue;
            }
            if role == 2 {
                col = Some(m);
            } else if role == 1 {
                let (_, mm, _, _) = governing_forces(&combos, *mi);
                beam_moment_sum += mm;
                let cpar = concrete.param_for(m.id.0);
                if let Some(sec) = concrete_design::section_of(model, m, &cpar) {
                    beam_h = beam_h.max(sec.h / 1e3);
                }
            }
        }
        let (Some(col), true) = (col, beam_moment_sum > 0.0 && beam_h > 0.0) else {
            continue;
        };
        let cpar = concrete.param_for(col.id.0);
        let (Some(sec), Some(res)) = (
            concrete_design::section_of(model, col, &cpar),
            concrete_design::resolve_materials(model, concrete, col, &cpar),
        ) else {
            continue;
        };
        // Demand estimate Vj ≈ ηjb·Σ|M_beam|/(0.9·h_beam) (partial:
        // column shear above the joint not subtracted).
        let demand = eta_jb * beam_moment_sum / (0.9 * beam_h);
        let capacity = gb::joint_core_capacity(&c, res.mat.ft * 1e6, sec.b / 1e3, sec.h / 1e3);
        out.rows.push(SeismicRow {
            member: col.id.0,
            label: "Joint core shear",
            clause: "GB 50011 §6.2.6 (partial, simplified)",
            ratio: demand / capacity.max(1.0),
            demand,
            capacity,
            combo: String::new(),
            detail: vec![("node", node.id.0 as f64), ("eta_jb", eta_jb)],
        });
        if let Some(sum) = out.members.iter_mut().find(|s| s.member == col.id.0) {
            let ratio = demand / capacity.max(1.0);
            if ratio > sum.ratio {
                sum.ratio = ratio;
                sum.governing = "Joint core shear";
            }
        }
    }

    out.rows
        .sort_by(|a, b| (a.member, a.label).cmp(&(b.member, b.label)));
    Ok(out)
}

/// Keep only the governing row per global check label.
fn push_global(out: &mut SeismicResults, row: SeismicRow) {
    match out.global_rows.iter_mut().find(|r| r.label == row.label) {
        Some(old) if old.ratio >= row.ratio => {}
        Some(old) => *old = row,
        None => out.global_rows.push(row),
    }
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Seismic demo: the RC concrete demo frame with seismic parameters
/// set (7度 0.10g, site II, group 2, frame) and a rare-drift demand so
/// every global check row appears.
pub fn seismic_demo_frame() -> EditModel {
    let mut m = concrete_design::concrete_demo_frame();
    let wind_combo = m
        .combinations()
        .iter()
        .find(|c| c.name == "ULS2")
        .map(|c| c.id.0);
    m.edit_loads(|l| {
        l.seismic.rare_drift_demand = 1.0 / 80.0;
        l.seismic.period = 0.9;
        if let Some(id) = wind_combo {
            l.seismic.combos = vec![id];
        }
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "seismic_design_tests.rs"]
mod tests;
