//! Civil NX *Design › Composite Design* — steel–concrete composite
//! bridge girder design (composite round, 2026-12), JTG/T D64-01 /
//! GB 50917 *style* via [`design_codes::composite`].
//!
//! [`CompositeData`] (saved in `LoadsData::composite`) holds the
//! editable code coefficients (all **partial**, secondary-source
//! values — see the core module), named composite section definitions
//! (steel plates / web count / deck / materials / studs / unbraced
//! length / effective-width inputs / deck rebar / shrinkage /
//! temperature gradient / fatigue detail), member assignments and the
//! stage-combination roles.  [`run`] checks every assigned member at
//! both ends (i/j):
//!
//! - staged fibre stresses (erection + wet deck on the steel section,
//!   superimposed dead on the long-term composite section, live on the
//!   short-term section) accumulated with shrinkage redistribution and
//!   the deck temperature gradient; steel stress vs `f_y`, deck
//!   compression vs `f_cd`, deck tension vs `f_td`;
//! - ULS flexure: sagging plastic capacity with partial shear
//!   connection from the provided studs (or a degree override),
//!   hogging capacity from the deck longitudinal reinforcement;
//! - web shear, construction-stage lateral-torsional buckling
//!   (erection + wet-deck moment vs `χ_LT·M_pl,steel`);
//! - headed studs: required vs provided over the shear span, spacing
//!   vs the elastic shear flow (superimposed + live), deck
//!   longitudinal shear;
//! - fatigue stress-range ratios (steel bottom fibre and stud shank)
//!   from the live-load role.
//!
//! Stage-role combinations are expected to be *incremental* (the
//! superimposed / live roles carry only their own stage's actions);
//! the ULS role carries the full factored combination.  An empty role
//! list means "no action" and is warned about, never silently treated
//! as all combinations.  Moments are sagging positive, stresses
//! compression positive (core convention).

use std::collections::HashMap;

use design_codes::composite::{
    self as comp, CompositeCoefficients, CompositeSection, DeckShearInput, EffectiveWidthInput,
    FibreStresses, HoggingInput, Plate, StageMoments, StudInput, TemperatureGradient,
};
use nx_i18n::trf;
use serde::{Deserialize, Serialize};

use crate::app_state::AnalysisResult;
use crate::edit_model::EditModel;

// ── Coefficient mirror (serde) ───────────────────────────────────────────

macro_rules! coeff_mirror {
    ([$($f:ident),* $(,)?]) => {
        /// Serde mirror of [`CompositeCoefficients`] (code defaults).
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct CompositeCoeffMirror { $(pub $f: f64,)* }
        impl Default for CompositeCoeffMirror {
            fn default() -> Self { Self::from(CompositeCoefficients::default()) }
        }
        impl From<CompositeCoefficients> for CompositeCoeffMirror {
            fn from(c: CompositeCoefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl CompositeCoeffMirror {
            pub fn to_crate(&self) -> CompositeCoefficients {
                CompositeCoefficients { $($f: self.$f,)* }
            }
            /// `(key, value)` mutable access for the GUI grid.
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!([
    eff_width_span_divisor,
    eff_width_deck_thickness_mult,
    creep_phi,
    aging_chi,
    shrinkage_strain,
    thermal_alpha,
    stress_block_factor,
    partial_connection_exponent,
    web_shear_coeff,
    ltb_mcr_coeff,
    ltb_alpha,
    poisson_ratio,
    stud_concrete_coeff,
    stud_steel_coeff,
    stud_resistance_factor,
    stud_max_spacing_deck_mult,
    stud_max_spacing_abs,
    deck_shear_concrete_coeff,
    deck_shear_reinf_coeff,
    fatigue_detail_category,
    fatigue_ref_cycles,
    fatigue_slope_exponent,
    fatigue_gamma,
]);

// ── Input data ───────────────────────────────────────────────────────────

/// One named composite section definition (mm / MPa).  Zero fields
/// documented per field inherit / auto-resolve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CompositeSectionDef {
    pub name: String,
    pub top_flange_width: f64,
    pub top_flange_thickness: f64,
    /// Clear web height between flanges.
    pub web_height: f64,
    pub web_thickness: f64,
    /// 1 = I girder, 2 = box girder.
    pub web_count: u32,
    pub bottom_flange_width: f64,
    pub bottom_flange_thickness: f64,
    /// Effective deck width; 0 = estimate from span / spacing / deck
    /// width (core `effective_width`, partial).
    pub deck_beff: f64,
    pub deck_thickness: f64,
    pub haunch_height: f64,
    pub es: f64,
    pub fy: f64,
    pub ec: f64,
    pub fck: f64,
    pub fcd: f64,
    pub fcu_k: f64,
    pub ftd: f64,
    /// Effective-width inputs (mm): span, girder spacing, physical
    /// deck width tributary to the girder.
    pub span: f64,
    pub girder_spacing: f64,
    pub deck_width: f64,
    /// Unbraced length for construction-stage LTB (mm); 0 = skip.
    pub unbraced_length: f64,
    /// Headed studs: diameter / ultimate strength / default layout
    /// (assignments may override per-row count and spacing).
    pub stud_diameter: f64,
    pub stud_fu: f64,
    pub studs_per_row: u32,
    pub stud_spacing: f64,
    /// Deck longitudinal reinforcement for hogging (mm² in `b_eff`,
    /// MPa, elevation above the steel bottom; 0 = 40 mm below deck top).
    pub rebar_area: f64,
    pub rebar_fsd: f64,
    pub rebar_y: f64,
    /// Deck transverse reinforcement crossing one longitudinal shear
    /// plane (mm²/mm) and its design yield strength (MPa).
    pub transverse_reinf_per_length: f64,
    pub transverse_fsd: f64,
    /// Longitudinal shear planes in the deck (2 for an I girder).
    pub shear_planes: f64,
    /// Shrinkage strain override; 0 = coefficient value.
    pub shrinkage_eps: f64,
    /// Deck temperature gradient: deck top minus steel (°C) and
    /// curvature restraint 0 (free) … 1 (fully restrained).
    pub temp_delta_t: f64,
    pub temp_restraint: f64,
    /// Fatigue: detail category override (MPa, 0 = coefficient) and
    /// design cycles (0 = check against the detail category directly).
    pub fatigue_detail: f64,
    pub fatigue_cycles: f64,
}

impl Default for CompositeSectionDef {
    fn default() -> Self {
        CompositeSectionDef {
            name: "CG1".into(),
            top_flange_width: 400.0,
            top_flange_thickness: 20.0,
            web_height: 1400.0,
            web_thickness: 14.0,
            web_count: 1,
            bottom_flange_width: 600.0,
            bottom_flange_thickness: 28.0,
            deck_beff: 0.0,
            deck_thickness: 250.0,
            haunch_height: 0.0,
            es: 206_000.0,
            fy: 345.0,
            ec: 34_500.0,
            fck: 26.8,
            fcd: 18.4,
            fcu_k: 40.0,
            ftd: 1.65,
            span: 30_000.0,
            girder_spacing: 3_000.0,
            deck_width: 3_000.0,
            unbraced_length: 5_000.0,
            stud_diameter: 22.0,
            stud_fu: 400.0,
            studs_per_row: 3,
            stud_spacing: 150.0,
            rebar_area: 2_500.0,
            rebar_fsd: 360.0,
            rebar_y: 0.0,
            transverse_reinf_per_length: 0.75,
            transverse_fsd: 360.0,
            shear_planes: 2.0,
            shrinkage_eps: 0.0,
            temp_delta_t: 0.0,
            temp_restraint: 0.0,
            fatigue_detail: 0.0,
            fatigue_cycles: 2.0e6,
        }
    }
}

impl CompositeSectionDef {
    /// Resolve to the core section (effective width estimated when
    /// `deck_beff` is 0).  Returns the section and the `b_eff` used.
    pub fn to_section(
        &self,
        coeff: &CompositeCoefficients,
    ) -> Result<(CompositeSection, f64), String> {
        let mut sec = CompositeSection {
            top_flange: Plate {
                width: self.top_flange_width,
                thickness: self.top_flange_thickness,
            },
            web_height: self.web_height,
            web_thickness: self.web_thickness,
            web_count: self.web_count,
            bottom_flange: Plate {
                width: self.bottom_flange_width,
                thickness: self.bottom_flange_thickness,
            },
            deck_beff: self.deck_beff,
            deck_thickness: self.deck_thickness,
            haunch_height: self.haunch_height,
            es: self.es,
            fy: self.fy,
            ec: self.ec,
            fck: self.fck,
            fcd: self.fcd,
            fcu_k: self.fcu_k,
            ftd: self.ftd,
        };
        if sec.deck_beff <= 0.0 {
            if self.span <= 0.0 || self.girder_spacing <= 0.0 || self.deck_width <= 0.0 {
                return Err(trf!(
                    "composite section {}: effective width needs span / girder spacing / deck width (or enter b_eff)",
                    "组合截面 {}：有效宽度需要跨度/梁距/桥面板宽度（或直接输入 b_eff）",
                    self.name
                ));
            }
            sec.deck_beff = comp::effective_width(
                &sec,
                &EffectiveWidthInput {
                    span: self.span,
                    girder_spacing: self.girder_spacing,
                    deck_width: self.deck_width,
                },
                coeff,
            )
            .beff;
        }
        sec.validate().map_err(|e| format!("{}: {e}", self.name))?;
        if self.stud_diameter <= 0.0 || self.stud_fu <= 0.0 {
            return Err(trf!(
                "composite section {}: stud diameter / fu must be positive",
                "组合截面 {}：栓钉直径/fu 必须为正",
                self.name
            ));
        }
        Ok((sec, sec.deck_beff))
    }

    /// Coefficients with this section's shrinkage / fatigue overrides.
    pub fn coeff_for(&self, base: &CompositeCoefficients) -> CompositeCoefficients {
        let mut c = *base;
        if self.shrinkage_eps > 0.0 {
            c.shrinkage_strain = self.shrinkage_eps;
        }
        if self.fatigue_detail > 0.0 {
            c.fatigue_detail_category = self.fatigue_detail;
        }
        c
    }

    /// Reinforcement elevation (mm above steel bottom).
    pub fn rebar_elevation(&self, sec: &CompositeSection) -> f64 {
        if self.rebar_y > 0.0 {
            self.rebar_y
        } else {
            (sec.total_depth() - 40.0).max(sec.deck_bottom_y())
        }
    }
}

/// Member assignment to a composite section definition.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CompositeAssign {
    pub member: u32,
    /// Index into [`CompositeData::sections`].
    pub section: usize,
    /// Shear span for the stud count (mm); 0 = half the section span
    /// (or the member length when the span is not entered).
    pub shear_span: f64,
    /// Studs per row override; 0 = section default.
    pub studs_per_row: u32,
    /// Stud spacing provided (mm); 0 = section default.
    pub stud_spacing: f64,
    /// Studs provided in one shear span; 0 = derive from
    /// spacing × per-row over the shear span.
    pub provided_studs: f64,
    /// Degree of shear connection override η; 0 = from provided studs.
    pub degree_override: f64,
}

impl Default for CompositeAssign {
    fn default() -> Self {
        CompositeAssign {
            member: 0,
            section: 0,
            shear_span: 0.0,
            studs_per_row: 0,
            stud_spacing: 0.0,
            provided_studs: 0.0,
            degree_override: 0.0,
        }
    }
}

/// Composite design input (persisted in the project file).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CompositeData {
    pub coeff: CompositeCoeffMirror,
    /// Bending plane: 2 = depth along local z (My, Vz; Civil NX
    /// default, vertical bending), 1 = depth along local y (Mz, Vy).
    pub axis: u8,
    pub sections: Vec<CompositeSectionDef>,
    pub members: Vec<CompositeAssign>,
    /// Stage-role combination ids (incremental stage actions; empty =
    /// none, warned in the run).
    pub combos_erection: Vec<u32>,
    pub combos_wet_deck: Vec<u32>,
    pub combos_superimposed: Vec<u32>,
    pub combos_live: Vec<u32>,
    /// ULS combination ids (full factored combination).
    pub combos_uls: Vec<u32>,
}

impl Default for CompositeData {
    fn default() -> Self {
        CompositeData {
            coeff: CompositeCoeffMirror::default(),
            axis: 2,
            sections: Vec::new(),
            members: Vec::new(),
            combos_erection: Vec::new(),
            combos_wet_deck: Vec::new(),
            combos_superimposed: Vec::new(),
            combos_live: Vec::new(),
            combos_uls: Vec::new(),
        }
    }
}

impl CompositeData {
    pub fn is_default(&self) -> bool {
        *self == CompositeData::default()
    }
    pub fn assign_for(&self, member: u32) -> Option<&CompositeAssign> {
        self.members.iter().find(|a| a.member == member)
    }
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=2).contains(&self.axis) {
            return Err(trf!(
                "bending axis must be 1 (local y) or 2 (local z)",
                "弯曲轴必须为 1（局部 y）或 2（局部 z）"
            ));
        }
        let coeff = self.coeff.to_crate();
        for s in &self.sections {
            s.to_section(&coeff)?;
        }
        for a in &self.members {
            if a.section >= self.sections.len() {
                return Err(trf!(
                    "member {}: composite section index {} out of range",
                    "构件 {}：组合截面序号 {} 越界",
                    a.member,
                    a.section
                ));
            }
        }
        Ok(())
    }
}

// ── Results ──────────────────────────────────────────────────────────────

/// One check row at one member end.
#[derive(Debug, Clone, PartialEq)]
pub struct CompositeRow {
    pub member: u32,
    /// "i" / "j".
    pub end: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub detail: Vec<(&'static str, f64)>,
}

impl CompositeRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

/// Per-end summary: stage moments / stresses and governing check.
#[derive(Debug, Clone, PartialEq)]
pub struct CompositeEndSummary {
    pub member: u32,
    pub end: &'static str,
    pub section: String,
    pub beff: f64,
    /// Degree of shear connection η used (clamped 0…1 for capacity).
    pub eta: f64,
    /// Stage moments (N·mm, sagging +): erection / wet / superimposed / live.
    pub stage_moments: [f64; 4],
    /// Stage stress increments (MPa, compression +).
    pub stage_stresses: [FibreStresses; 4],
    pub shrinkage_stresses: FibreStresses,
    pub temperature_stresses: FibreStresses,
    /// Mechanical stages + shrinkage + temperature.
    pub total_stresses: FibreStresses,
    pub uls_sagging_moment: f64,
    pub uls_hogging_moment: f64,
    pub governing: &'static str,
    pub ratio: f64,
}

/// Per-member summary (governing over both ends).
#[derive(Debug, Clone, PartialEq)]
pub struct CompositeMemberSummary {
    pub member: u32,
    pub section: String,
    pub governing: &'static str,
    pub governing_end: &'static str,
    pub ratio: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct CompositeResults {
    pub rows: Vec<CompositeRow>,
    pub ends: Vec<CompositeEndSummary>,
    pub members: Vec<CompositeMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl CompositeResults {
    pub fn n_ng(&self) -> usize {
        self.members.iter().filter(|m| m.ratio > 1.0).count()
    }
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.members.iter().map(|m| (m.member, m.ratio)).collect()
    }
    pub fn report_markdown(&self, data: &CompositeData) -> String {
        let mut s = String::new();
        s.push_str("# Composite bridge design check — JTG/T D64-01 / GB 50917 style\n\n");
        s.push_str(&format!(
            "Sections defined: {} · members checked: {} · NG members: {} · skipped: {}\n\n",
            data.sections.len(),
            self.members.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str("## Members\n\n| Member | Section | Governing check | End | Ratio | Result |\n|---|---|---|---|---|---|\n");
        for m in &self.members {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {:.3} | {} |\n",
                m.member,
                m.section,
                m.governing,
                m.governing_end,
                m.ratio,
                if m.ratio <= 1.0 { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Staged stresses per end (MPa, compression +)\n\n| Member | End | b_eff (mm) | η | M erection / wet / superimposed / live (kN·m) | Steel bottom (total) | Steel top (total) | Deck bottom (total) | Deck top (total) |\n|---|---|---|---|---|---|---|---|---|\n");
        for e in &self.ends {
            let m = e.stage_moments;
            s.push_str(&format!(
                "| {} | {} | {:.0} | {:.3} | {:.0} / {:.0} / {:.0} / {:.0} | {:.1} | {:.1} | {:.2} | {:.2} |\n",
                e.member,
                e.end,
                e.beff,
                e.eta,
                m[0] / 1e6,
                m[1] / 1e6,
                m[2] / 1e6,
                m[3] / 1e6,
                e.total_stresses.steel_bottom,
                e.total_stresses.steel_top,
                e.total_stresses.deck_bottom,
                e.total_stresses.deck_top
            ));
        }
        s.push_str("\n## Check rows\n\n| Member | End | Check | Basis | Demand | Capacity | Ratio | Combination | Result |\n|---|---|---|---|---|---|---|---|---|\n");
        for r in &self.rows {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {:.4} | {:.4} | {:.3} | {} | {} |\n",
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
            "\nNotes: every coefficient is partial (JTG/T D64-01 / GB 50917 / GB 50017 / \
             EN 1994-2 style analogues from secondary sources, GUI-editable); re-check \
             against the printed standards. Stage-role combinations are incremental \
             stage actions; shrinkage (AAEM) and the deck temperature gradient are added \
             to the cumulative mechanical stresses. Partial shear connection interpolates \
             between the steel-alone and full-composite plastic moments; hogging neglects \
             concrete tension and steel local buckling; web shear buckling, deck punching, \
             stud group/edge effects, creep redistribution beyond the long-term modular \
             ratio, and construction-stage local buckling are not modelled. Fatigue uses \
             the live-role stress range (zero-to-live) against an editable detail category.\n",
        );
        s
    }
}

// ── Force extraction ─────────────────────────────────────────────────────

/// Section forces at an element end: `(M sagging positive N·mm, V N)`.
/// Copied from `psc_design::end_forces_full` (same sign convention:
/// axis 2 = depth along local z, My/Vz vertical bending; axis 1 = Mz/Vy).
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

/// Governing forces of one role at one end.
#[derive(Debug, Clone, Default)]
struct RoleForce {
    /// Max-|M| moment, sign preserved (N·mm), with its shear / combo.
    m: f64,
    v_at_m: f64,
    combo: String,
    /// Max-|V| shear, sign preserved (N).
    v_max: f64,
    /// Most sagging / most hogging moments (ULS), with combos.
    m_sag: f64,
    m_sag_combo: String,
    m_hog: f64,
    m_hog_combo: String,
}

fn role_force(
    combos: &[&crate::app_state::ComboResult],
    mi: usize,
    j_end: bool,
    axis: u8,
) -> RoleForce {
    let mut out = RoleForce::default();
    let mut first = true;
    for combo in combos {
        let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> = match &combo.min {
            Some(mn) => vec![
                (&combo.result, format!("{} (max)", combo.name)),
                (mn, format!("{} (min)", combo.name)),
            ],
            None => vec![(&combo.result, combo.name.clone())],
        };
        for (r, name) in sides {
            let Some((m, v)) = end_forces(r, mi, j_end, axis) else {
                continue;
            };
            if first || m.abs() > out.m.abs() {
                out.m = m;
                out.v_at_m = v;
                out.combo = name.clone();
            }
            if v.abs() > out.v_max.abs() {
                out.v_max = v;
            }
            if first || m > out.m_sag {
                out.m_sag = m;
                out.m_sag_combo = name.clone();
            }
            if first || m < out.m_hog {
                out.m_hog = m;
                out.m_hog_combo = name;
            }
            first = false;
        }
    }
    out
}

// ── Run ──────────────────────────────────────────────────────────────────

const CLAUSE: &str = "JTG/T D64-01 / GB 50917 style (partial)";

/// Run the composite design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<CompositeResults, String> {
    let data = &model.loads().composite;
    data.validate()?;
    if data.sections.is_empty() {
        return Err(trf!(
            "no composite sections: define a composite section first",
            "没有组合截面：请先定义组合截面"
        ));
    }
    if data.members.is_empty() {
        return Err(trf!(
            "no composite member assignments: assign members to a composite section first",
            "没有组合构件分配：请先将构件分配到组合截面"
        ));
    }
    let coeff = data.coeff.to_crate();
    let mut out = CompositeResults::default();

    // Resolve the five stage roles; empty = no action (warned).
    let roles: [(&str, &Vec<u32>); 5] = [
        ("erection", &data.combos_erection),
        ("wet deck", &data.combos_wet_deck),
        ("superimposed dead", &data.combos_superimposed),
        ("live", &data.combos_live),
        ("ULS", &data.combos_uls),
    ];
    let mut role_combos: Vec<Vec<&crate::app_state::ComboResult>> = Vec::new();
    for (name, ids) in roles {
        if ids.is_empty() {
            out.warnings.push(format!(
                "stage role '{name}': no combinations selected — treated as no action"
            ));
        }
        let found: Vec<_> = an
            .combinations
            .iter()
            .filter(|x| ids.contains(&x.combination.0))
            .collect();
        if !ids.is_empty() && found.len() < ids.len() {
            out.warnings.push(format!(
                "stage role '{name}': {} of {} combination(s) not in the analysis results",
                ids.len() - found.len(),
                ids.len()
            ));
        }
        role_combos.push(found);
    }
    let (erection, wet, superimposed, live, uls) = (
        &role_combos[0],
        &role_combos[1],
        &role_combos[2],
        &role_combos[3],
        &role_combos[4],
    );
    let unassigned = model
        .members()
        .iter()
        .filter(|m| data.assign_for(m.id.0).is_none())
        .count();
    if unassigned > 0 {
        out.warnings.push(format!(
            "{unassigned} model member(s) have no composite assignment (not checked)"
        ));
    }

    for assign in &data.members {
        let Some(mi) = model.members().iter().position(|m| m.id.0 == assign.member) else {
            out.warnings.push(format!(
                "member {}: not in the model (assignment skipped)",
                assign.member
            ));
            out.n_skipped += 1;
            continue;
        };
        let def = &data.sections[assign.section];
        let c = def.coeff_for(&coeff);
        let (sec, beff) = match def.to_section(&c) {
            Ok(v) => v,
            Err(e) => {
                out.warnings.push(e);
                out.n_skipped += 1;
                continue;
            }
        };
        let member_len_mm = model.member_length(model.members()[mi].id).unwrap_or(0.0) * 1e3;
        let shear_span = if assign.shear_span > 0.0 {
            assign.shear_span
        } else if def.span > 0.0 {
            def.span / 2.0
        } else {
            member_len_mm
        };
        let studs_per_row = if assign.studs_per_row > 0 {
            assign.studs_per_row
        } else {
            def.studs_per_row
        };
        let spacing = if assign.stud_spacing > 0.0 {
            assign.stud_spacing
        } else {
            def.stud_spacing
        };
        let provided = if assign.provided_studs > 0.0 {
            assign.provided_studs
        } else if spacing > 0.0 {
            shear_span / spacing * studs_per_row as f64
        } else {
            0.0
        };
        let stud = StudInput {
            diameter: def.stud_diameter,
            fu: def.stud_fu,
        };
        let stud_cap = comp::stud_capacity(&sec, &stud, &c);
        let full = comp::plastic_moment_full(&sec, &c);
        let eta_raw = if assign.degree_override > 0.0 {
            assign.degree_override
        } else {
            comp::degree_of_connection(provided, stud_cap.capacity, full.longitudinal_shear_force)
        };
        let partial = comp::plastic_moment_partial(&sec, eta_raw, &c);
        let hogging = comp::plastic_moment_hogging(
            &sec,
            &HoggingInput {
                rebar_area: def.rebar_area,
                rebar_fsd: def.rebar_fsd,
                rebar_y: def.rebar_elevation(&sec),
            },
        );
        if !hogging.rebar_yields {
            out.warnings.push(format!(
                "member {} ({}): deck rebar force exceeds steel balance — hogging capacity capped (partial)",
                assign.member, def.name
            ));
        }
        let web_shear = comp::web_shear_capacity(&sec, &c);
        let ltb =
            (def.unbraced_length > 0.0).then(|| comp::ltb_check(&sec, def.unbraced_length, &c));
        let set = comp::section_set(&sec, &c);
        let required = comp::required_studs(full.longitudinal_shear_force, stud_cap.capacity);
        let cycles = (def.fatigue_cycles > 0.0).then_some(def.fatigue_cycles);

        let mut member_best: Option<(&'static str, &'static str, f64)> = None;
        for (j_end, end) in [(false, "i"), (true, "j")] {
            let f_er = role_force(erection, mi, j_end, data.axis);
            let f_wet = role_force(wet, mi, j_end, data.axis);
            let f_sup = role_force(superimposed, mi, j_end, data.axis);
            let f_live = role_force(live, mi, j_end, data.axis);
            let f_uls = role_force(uls, mi, j_end, data.axis);
            let moments = StageMoments {
                m_steel_erection: f_er.m,
                m_wet_deck: f_wet.m,
                m_superimposed_dead: f_sup.m,
                m_live: f_live.m,
            };
            let staged = comp::staged_stresses(&sec, &moments, &c);
            let temp = comp::temperature_stresses(
                &sec,
                &TemperatureGradient {
                    delta_t: def.temp_delta_t,
                    curvature_restraint: def.temp_restraint,
                },
                &c,
            );
            let total = staged.cumulative_total + temp.stresses;
            let mut rows: Vec<CompositeRow> = Vec::new();
            let mut push = |label, ratio, demand, capacity, combo: &str, detail| {
                rows.push(CompositeRow {
                    member: assign.member,
                    end,
                    label,
                    clause: CLAUSE,
                    ratio,
                    demand,
                    capacity,
                    combo: combo.to_string(),
                    detail,
                });
            };
            // Staged stress ratios (cumulative + shrinkage + temperature).
            push(
                "Steel stress (staged)",
                total.max_steel_abs() / sec.fy,
                total.max_steel_abs(),
                sec.fy,
                "",
                vec![
                    ("steel_bottom_MPa", total.steel_bottom),
                    ("steel_top_MPa", total.steel_top),
                ],
            );
            let deck_comp = total.deck_bottom.max(total.deck_top).max(0.0);
            push(
                "Deck stress compression",
                deck_comp / sec.fcd,
                deck_comp,
                sec.fcd,
                "",
                vec![
                    ("deck_bottom_MPa", total.deck_bottom),
                    ("deck_top_MPa", total.deck_top),
                ],
            );
            let deck_tens = (-total.deck_bottom.min(total.deck_top)).max(0.0);
            push(
                "Deck stress tension",
                deck_tens / sec.ftd,
                deck_tens,
                sec.ftd,
                "",
                vec![
                    ("deck_bottom_MPa", total.deck_bottom),
                    ("deck_top_MPa", total.deck_top),
                ],
            );
            // Construction-stage LTB (steel alone, erection + wet deck).
            if let Some(ltb) = &ltb {
                let m_constr = f_er.m + f_wet.m;
                push(
                    "Construction LTB",
                    m_constr.abs() / ltb.moment_capacity.max(1.0),
                    m_constr.abs() / 1e6,
                    ltb.moment_capacity / 1e6,
                    &f_wet.combo,
                    vec![
                        ("Mcr_kNm", ltb.m_cr / 1e6),
                        ("chi_LT", ltb.chi_lt),
                        ("lambda_LT", ltb.lambda_lt),
                        ("Lb_mm", def.unbraced_length),
                    ],
                );
            }
            // ULS flexure / shear (only when the ULS role is set).
            if !uls.is_empty() {
                push(
                    "ULS flexure sagging (partial connection)",
                    f_uls.m_sag.max(0.0) / partial.moment_capacity.max(1.0),
                    f_uls.m_sag.max(0.0) / 1e6,
                    partial.moment_capacity / 1e6,
                    &f_uls.m_sag_combo,
                    vec![
                        ("eta", partial.eta),
                        ("M_full_kNm", partial.moment_full_connection / 1e6),
                        ("M_steel_kNm", partial.moment_steel_alone / 1e6),
                    ],
                );
                push(
                    "ULS flexure hogging",
                    (-f_uls.m_hog).max(0.0) / hogging.moment_capacity.max(1.0),
                    (-f_uls.m_hog).max(0.0) / 1e6,
                    hogging.moment_capacity / 1e6,
                    &f_uls.m_hog_combo,
                    vec![("rebar_force_kN", hogging.rebar_force / 1e3)],
                );
                push(
                    "Web shear",
                    f_uls.v_max.abs() / web_shear.capacity.max(1.0),
                    f_uls.v_max.abs() / 1e3,
                    web_shear.capacity / 1e3,
                    &f_uls.combo,
                    vec![("web_area_mm2", web_shear.web_area)],
                );
            }
            // Studs: required vs provided over the shear span.
            push(
                "Studs required vs provided",
                if provided > 0.0 {
                    required.exact / provided
                } else {
                    f64::INFINITY
                },
                required.exact,
                provided,
                "",
                vec![
                    ("required_count", required.count as f64),
                    ("stud_capacity_kN", stud_cap.capacity / 1e3),
                    ("Vl_kN", full.longitudinal_shear_force / 1e3),
                    ("shear_span_mm", shear_span),
                    ("eta", partial.eta),
                ],
            );
            // Elastic shear flow from superimposed + live (service).
            let q_service = comp::shear_flow(&set.short_term, f_sup.v_at_m + f_live.v_at_m).abs();
            let spacing_check = comp::stud_spacing_check(
                &sec,
                q_service,
                studs_per_row,
                spacing,
                stud_cap.capacity,
                &c,
            );
            let spacing_ratio = if spacing_check.spacing_ok {
                spacing_check.ratio
            } else {
                spacing_check
                    .ratio
                    .max(spacing / spacing_check.max_spacing.max(1.0))
            };
            push(
                "Stud spacing / shear flow",
                spacing_ratio,
                q_service,
                spacing_check.q_capacity,
                &f_live.combo,
                vec![
                    ("spacing_mm", spacing),
                    ("max_spacing_mm", spacing_check.max_spacing),
                    ("studs_per_row", studs_per_row as f64),
                ],
            );
            let deck_shear = comp::deck_longitudinal_shear(
                &sec,
                &DeckShearInput {
                    q_demand: q_service,
                    shear_planes: def.shear_planes,
                    transverse_reinf_per_length: def.transverse_reinf_per_length,
                    reinf_fsd: def.transverse_fsd,
                },
                &c,
            );
            push(
                "Deck longitudinal shear",
                deck_shear.ratio,
                deck_shear.v_demand_per_plane,
                deck_shear.v_capacity_per_plane,
                &f_live.combo,
                vec![("shear_planes", def.shear_planes)],
            );
            // Fatigue from the live role (zero-to-live stress range).
            if !live.is_empty() {
                let d_steel = staged.stages[3].stresses.steel_bottom.abs();
                let fat_steel = comp::fatigue_check(d_steel, cycles, &c);
                push(
                    "Fatigue steel bottom fibre",
                    fat_steel.ratio,
                    d_steel,
                    fat_steel.allowable,
                    &f_live.combo,
                    vec![("cycles", def.fatigue_cycles)],
                );
                let d_q = comp::shear_flow(&set.short_term, f_live.v_at_m).abs();
                let d_stud = comp::stud_stress_range(d_q, spacing, studs_per_row, &stud);
                let fat_stud = comp::fatigue_check(d_stud, cycles, &c);
                push(
                    "Fatigue stud shear",
                    fat_stud.ratio,
                    d_stud,
                    fat_stud.allowable,
                    &f_live.combo,
                    vec![("delta_q_N_per_mm", d_q), ("cycles", def.fatigue_cycles)],
                );
            }

            let governing = rows
                .iter()
                .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
                .map(|r| (r.label, r.ratio))
                .unwrap_or(("—", 0.0));
            if member_best.is_none_or(|(_, _, q)| governing.1 > q) {
                member_best = Some((governing.0, end, governing.1));
            }
            out.ends.push(CompositeEndSummary {
                member: assign.member,
                end,
                section: def.name.clone(),
                beff,
                eta: partial.eta,
                stage_moments: [f_er.m, f_wet.m, f_sup.m, f_live.m],
                stage_stresses: staged.stages.map(|s| s.stresses),
                shrinkage_stresses: staged.shrinkage.stresses,
                temperature_stresses: temp.stresses,
                total_stresses: total,
                uls_sagging_moment: f_uls.m_sag,
                uls_hogging_moment: f_uls.m_hog,
                governing: governing.0,
                ratio: governing.1,
            });
            out.rows.extend(rows);
        }
        let (gov, gov_end, ratio) = member_best.unwrap_or(("—", "i", 0.0));
        out.members.push(CompositeMemberSummary {
            member: assign.member,
            section: def.name.clone(),
            governing: gov,
            governing_end: gov_end,
            ratio,
        });
    }
    out.rows
        .sort_by(|a, b| (a.member, a.end, a.label).cmp(&(b.member, b.end, b.label)));
    Ok(out)
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Composite demo: 30 m simply supported composite girder, six 5 m
/// members, incremental stage load cases (steel self weight / wet
/// deck / superimposed dead / live) with the five role combinations
/// and every member assigned to the default section definition.
pub fn composite_demo() -> EditModel {
    use crate::edit_model::{ComboTerm, LoadCaseId, MemberUniformLoad3D, NodeId, SupportSpec};
    use crate::properties::{MATERIAL_DB, MaterialId, MaterialProp, SectionShape, UserShape};
    let mut m = EditModel::new();
    let row = MATERIAL_DB
        .iter()
        .find(|r| r.standard == "GB 50017-2017" && r.grade == "Q345")
        .unwrap();
    let mat = m
        .add_material(MaterialProp::from_db(MaterialId(0), row))
        .unwrap();
    let sec = m
        .add_section(
            "CG-steel",
            SectionShape::User(UserShape::I {
                h: 1.448,
                b: 0.600,
                tw: 0.014,
                tf: 0.028,
            }),
        )
        .unwrap();
    let mut nodes: Vec<NodeId> = Vec::new();
    for k in 0..=6 {
        nodes.push(m.add_node(k as f64 * 5.0, 0.0, 0.0).unwrap());
    }
    let mut members = Vec::new();
    for w in nodes.windows(2) {
        members.push(m.add_member(w[0], w[1]).unwrap());
    }
    // Simply supported: pinned at x = 0 (with torsional restraint Rx,
    // as a girder bearing pair provides), vertical/lateral roller at
    // x = 30 (translations Uy/Uz fixed, Ux free).
    m.set_support(
        nodes[0],
        SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
    )
    .unwrap();
    let roller = SupportSpec::custom([None, Some(0.0), Some(0.0), None, None, None]);
    m.set_support(nodes[6], roller).unwrap();
    m.assign_properties(&members, Some(mat), Some(sec)).unwrap();

    // Incremental stage cases (per girder): steel self weight, wet
    // deck 3.0 m × 0.25 m × 25 kN/m³, superimposed 8 kN/m, live 12 kN/m.
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    let wet = m.add_load_case("WetDeck").unwrap();
    let sup = m.add_load_case("Superimposed").unwrap();
    let live = m.add_load_case("Live").unwrap();
    for (case, w) in [(wet, -18_750.0), (sup, -8_000.0), (live, -12_000.0)] {
        m.set_active_case(case).unwrap();
        for &id in &members {
            m.set_member_uniform_load(id, MemberUniformLoad3D::new(0.0, 0.0, w))
                .unwrap();
        }
    }
    m.set_active_case(LoadCaseId(0)).unwrap();
    let mk = |m: &mut EditModel, name: &str, terms: &[(LoadCaseId, f64)]| {
        let id = m.add_load_combination(name).unwrap();
        m.set_combination_terms(
            id,
            terms
                .iter()
                .map(|&(case, factor)| ComboTerm { case, factor })
                .collect(),
        )
        .unwrap();
        id.0
    };
    let c_er = mk(&mut m, "Erection", &[(LoadCaseId(0), 1.0)]);
    let c_wet = mk(&mut m, "WetDeckStage", &[(wet, 1.0)]);
    let c_sup = mk(&mut m, "SuperimposedStage", &[(sup, 1.0)]);
    let c_live = mk(&mut m, "LiveStage", &[(live, 1.0)]);
    let c_uls = mk(
        &mut m,
        "ULS",
        &[(LoadCaseId(0), 1.2), (wet, 1.2), (sup, 1.2), (live, 1.4)],
    );
    m.edit_loads(|l| {
        let def = CompositeSectionDef {
            temp_delta_t: 12.0,
            ..Default::default()
        };
        l.composite.sections = vec![def];
        l.composite.members = members
            .iter()
            .map(|id| CompositeAssign {
                member: id.0,
                ..Default::default()
            })
            .collect();
        l.composite.combos_erection = vec![c_er];
        l.composite.combos_wet_deck = vec![c_wet];
        l.composite.combos_superimposed = vec![c_sup];
        l.composite.combos_live = vec![c_live];
        l.composite.combos_uls = vec![c_uls];
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "composite_design_tests.rs"]
mod tests;
