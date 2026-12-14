//! Civil NX roadmap P9: *Design › PSC Design* to JTG 3362-2018.
//!
//! [`PscDesignData`] (saved in `LoadsData::psc`) holds the design
//! parameters, the design material values (code defaults from the JTG
//! tables, every value editable), the reinforcement per section and the
//! design combinations per role.  [`run`] collects the design forces at
//! both ends of every design element from the analysis result and runs
//! the checks of [`design_codes::psc_design`].
//!
//! Prestress is taken from the construction-stage analysis (P8): the
//! *Tendon (CS)* case gives the prestress effects (primary + secondary,
//! after all losses) and the tendon loss table the effective tendon
//! stress σpe at every element end.  A role combination that itself
//! contains a *Tendon (CS)* term is used **without** that term (the
//! prestress enters each check the code's way — as resistance in the ULS,
//! as σpc in the SLS).  Secondary effects Mp2 / Vp2 = Tendon (CS) −
//! primary (Σ σpe·Ap·e, Σ σpe·Ap·e′).

use std::collections::HashMap;

use design_codes::psc_design::{
    self as pd, ConcreteDesign, DesignCoefficients, DesignSection, MemberClass, RebarGrade,
    SectionSteel, TendonSteel,
};
use design_codes::stage_section as sst;
use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::edit_model::{EditMember, EditModel, MemberId};
use crate::moving::DynSource;
use crate::properties::{SectionId, SectionShape, shape_section};
use nx_i18n::trf;

// ── Coefficient mirror (serde) ──────────────────────────────────────────

macro_rules! coeff_mirror {
    ([$($f:ident),* $(,)?]) => {
        /// Serde mirror of [`DesignCoefficients`] (code defaults).
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct CoeffMirror { $(pub $f: f64,)* }
        impl Default for CoeffMirror {
            fn default() -> Self { Self::from(DesignCoefficients::default()) }
        }
        impl From<DesignCoefficients> for CoeffMirror {
            fn from(c: DesignCoefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl CoeffMirror {
            pub fn to_crate(&self) -> DesignCoefficients {
                DesignCoefficients { $($f: self.$f,)* }
            }
            /// `(key, value)` mutable access for the GUI grid.
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!([
    gamma0,
    gamma_p2,
    alpha1_simple,
    alpha1_continuous,
    alpha2_psc,
    alpha3_flanged,
    vcs_coef,
    vcs_p_factor,
    vcs_rho_pv_factor,
    p_max,
    vsb_coef,
    upper_coef,
    lower_coef,
    lower_slab_factor,
    full_precast,
    full_cip,
    type_a_ftk,
    tp_full_precast,
    tp_full_cip,
    tp_ab_precast,
    tp_ab_cip,
    c1_deformed,
    c1_plain,
    c2_coef,
    c3_flexure,
    c3_slab,
    cover_max,
    rho_te_min,
    z_coef,
    b0_factor,
    camber_factor,
    span_limit,
    cantilever_limit,
    rc_no_precamber,
    conc_service,
    tendon_strand_service,
    tendon_external_service,
    tendon_bar_service,
    principal_comp,
    stirrup_tp_ftk,
    cs_comp,
    cs_comp_rc,
    cs_tens_low,
    cs_tens_high,
    cs_rho_low,
    cs_rho_high,
    cs_rebar,
    torsion_conc,
    torsion_steel,
    torsion_prestress,
    torsion_zeta_min,
    torsion_zeta_max,
    torsion_section,
    beta_t_num,
    beta_t_den,
    torsion_stirrup_min,
    torsion_long_min,
    eta_den,
    eta_zeta1_coef,
    eta_zeta2_base,
    eta_zeta2_slope,
    phi_coef,
    phi_exp,
    phi_lambda_ref,
    biaxial_alpha,
    axial_threshold,
]);

// ── Input data ──────────────────────────────────────────────────────────

/// Design values of one model material (MPa).  `code_*` helpers give the
/// JTG table values; every field is editable.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DesignMaterial {
    /// Model material id.
    pub material: u32,
    pub fcu_k: f64,
    pub fck: f64,
    pub ftk: f64,
    pub fcd: f64,
    pub ftd: f64,
    pub ec: f64,
    /// Longitudinal rebar / stirrup grade index into [`RebarGrade::ALL`].
    pub rebar: u8,
    pub stirrup: u8,
    /// Tendon steel index into [`TendonSteel::ALL`], fpk, fpd, f'pd, Ep.
    pub tendon: u8,
    pub fpk: f64,
    pub fpd: f64,
    pub fpd_c: f64,
    pub ep: f64,
}

impl Default for DesignMaterial {
    fn default() -> Self {
        Self::code(0, 50.0, 1, 1, 0, 1860.0)
    }
}

impl DesignMaterial {
    /// Code values for a concrete class / steel choice.
    pub fn code(material: u32, fcu_k: f64, rebar: u8, stirrup: u8, tendon: u8, fpk: f64) -> Self {
        let c = ConcreteDesign::jtg3362(fcu_k);
        let t = TendonSteel::ALL[tendon.min(2) as usize];
        Self {
            material,
            fcu_k,
            fck: c.fck,
            ftk: c.ftk,
            fcd: c.fcd,
            ftd: c.ftd,
            ec: c.ec,
            rebar,
            stirrup,
            tendon,
            fpk,
            fpd: t.fpd(fpk).unwrap_or((fpk * 1260.0 / 1860.0).round()),
            fpd_c: t.fpd_c(),
            ep: t.ep(),
        }
    }
    /// The code values for this entry's class and steel choice.
    pub fn code_default(&self) -> Self {
        Self::code(
            self.material,
            self.fcu_k,
            self.rebar,
            self.stirrup,
            self.tendon,
            self.fpk,
        )
    }
    pub fn rebar_grade(&self) -> RebarGrade {
        RebarGrade::ALL[self.rebar.min(2) as usize]
    }
    pub fn stirrup_grade(&self) -> RebarGrade {
        RebarGrade::ALL[self.stirrup.min(2) as usize]
    }
    pub fn tendon_steel(&self) -> TendonSteel {
        TendonSteel::ALL[self.tendon.min(2) as usize]
    }
    /// Is fpk a table value of the chosen steel (fpd from Table 3.2.3-2)?
    pub fn fpk_in_table(&self) -> bool {
        self.tendon_steel().fpd(self.fpk).is_some()
    }
}

/// Ordinary reinforcement of one section (mm², mm).  "Top" / "bottom"
/// are the physical faces of the section (polygon y up).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SectionRebar {
    pub section: u32,
    /// Longitudinal steel area, centroid distance from the face, bar
    /// diameter and clear cover.
    pub top_as: f64,
    pub top_a: f64,
    pub top_d: f64,
    pub top_c: f64,
    pub bottom_as: f64,
    pub bottom_a: f64,
    pub bottom_d: f64,
    pub bottom_c: f64,
    /// Stirrups: area of all legs Asv at spacing sv.
    pub asv: f64,
    pub sv: f64,
    /// Bent-up bars Σ Asb·sinθs (mm²).
    pub asb_sin: f64,
    /// Vertical prestressing bars Apv at spacing sp with effective stress.
    pub apv: f64,
    pub sp: f64,
    pub sigma_pv: f64,
    /// Torsion: one-leg closed-stirrup area Ast1 (mm²); 0 = Asv/2.
    #[serde(default)]
    pub ast1: f64,
    /// Torsion: longitudinal torsion steel Astl (mm², all around);
    /// 0 = top + bottom As.
    #[serde(default)]
    pub astl: f64,
}

impl Default for SectionRebar {
    fn default() -> Self {
        Self {
            section: 0,
            top_as: 0.0,
            top_a: 50.0,
            top_d: 16.0,
            top_c: 30.0,
            bottom_as: 0.0,
            bottom_a: 50.0,
            bottom_d: 16.0,
            bottom_c: 30.0,
            asv: 0.0,
            sv: 200.0,
            asb_sin: 0.0,
            apv: 0.0,
            sp: 500.0,
            sigma_pv: 0.0,
            ast1: 0.0,
            astl: 0.0,
        }
    }
}

/// Which checks to run.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CheckSwitches {
    pub flexure: bool,
    pub shear: bool,
    pub crack: bool,
    pub principal: bool,
    pub stress: bool,
    pub construction: bool,
    pub crack_width: bool,
    pub deflection: bool,
    /// Torsion + shear–torsion (§5.5 style, partial).
    #[serde(default = "default_true")]
    pub torsion: bool,
    /// Eccentric compression / tension, axial stability, biaxial
    /// (§5.3 style, partial).
    #[serde(default = "default_true")]
    pub eccentric: bool,
}

fn default_true() -> bool {
    true
}

impl Default for CheckSwitches {
    fn default() -> Self {
        Self {
            flexure: true,
            shear: true,
            crack: true,
            principal: true,
            stress: true,
            construction: true,
            crack_width: true,
            deflection: true,
            torsion: true,
            eccentric: true,
        }
    }
}

/// All PSC design input of a model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PscDesignData {
    /// Design elements (element ids).
    pub members: Vec<u32>,
    /// Member class index into [`MemberClass::ALL`].
    pub class: u8,
    /// Precast (true) / cast-in-place or mortar-jointed segments.
    pub precast: bool,
    /// Bending plane: 2 = depth along local z (My, Vz; Civil NX default,
    /// section depth ∥ local z), 1 = depth along local y (Mz, Vy).
    pub axis: u8,
    /// Environment class 1..=7 (I…VII, Table 6.4.2).
    pub env: u8,
    /// Slab-type member (C3 = 1.15, 5.2.12 × 1.25).
    pub slab: bool,
    /// External tendons (σ ≤ 0.60fpk).
    pub external: bool,
    /// Design combinations per role (combination ids).
    pub uls: Vec<u32>,
    pub frequent: Vec<u32>,
    pub quasi: Vec<u32>,
    pub characteristic: Vec<u32>,
    /// Frequent combination of the vehicle / pedestrian loads only (no
    /// impact) for the deflection limit (§6.5.3).
    pub deflection: Vec<u32>,
    pub coeffs: CoeffMirror,
    pub materials: Vec<DesignMaterial>,
    pub rebar: Vec<SectionRebar>,
    /// `(element, section)`: design section other than the analysis one.
    pub design_sections: Vec<(u32, u32)>,
    /// Fixed f'cu during construction as a share of fcu,k (§7.2.3: ≥ 0.8
    /// at stressing).  Used when `strength_by_age` is off, or for elements
    /// without a time-dependent material / stage activation.
    pub construction_strength: f64,
    /// f'cu(t) = βcc(t)·fcu,k at each construction step from the element's
    /// concrete age (P8 TD material, MC90 βcc — JTG 3362 gives no strength
    /// development: partial).  Default on.
    pub strength_by_age: bool,
    /// Upper bound of βcc(t) for f'cu (1.0 = never above fcu,k).
    pub strength_age_cap: f64,
    /// §5.2.8 shear-check positions: 0 = auto (clause positions, snapped to
    /// element ends), 1 = every element end (P9 behaviour).
    pub shear_positions: u8,
    /// Half-width of the support diaphragm (m) — §5.2.8-2 1) interior
    /// supports; 0 = no diaphragm (h/2 only).  User input.
    pub diaphragm_half: f64,
    /// Element ends always checked for shear (manual additions).
    pub shear_extra: Vec<(u32, bool)>,
    pub checks: CheckSwitches,
    /// JTG D60 combination generator factors.
    pub d60: D60Factors,
    /// P10b: σp of the §7.1.5 tendon stress check of post-tensioned
    /// tendons: 0 = literal clause, σkt from the full characteristic
    /// combination (default, verified); 1 = exclude the effects already
    /// acting when the tendon is stressed (girder self weight at the
    /// tensioning stage: the CS *Load* source at the end of the tendon's
    /// stressing stage) — textbook practice, partial.  Pretensioned
    /// tendons are not modelled (all P8 tendons are post-tensioned).
    pub tendon_sigma_p: u8,
    /// Section basis of the elastic stresses (index into
    /// `design_codes::stage_section::SECTION_BASIS`): 0 = gross (P9
    /// behaviour, §6.1.5-3), 1 = net, 2 = transformed, 3 = JTG 3362 §6.1.5
    /// (prestress and construction-stage actions on the net section,
    /// service actions after grouting on the transformed section; verified
    /// against the clause text).  New data defaults to 3; files without the
    /// field load as 0 so old results are unchanged.
    #[serde(default)]
    pub section_basis: u8,
    /// Effective-length factor for eccentric-compression second-order /
    /// stability checks: l0 = factor × element length (user input,
    /// default 1.0; partial — no frame K-factor table).
    #[serde(default = "default_one")]
    pub eff_length_factor: f64,
}

fn default_one() -> f64 {
    1.0
}

/// §7.1.5 tendon stress increment `σp = αEp·σkt` (MPa) with `σkt` the
/// concrete tension at the tendon from the characteristic combination
/// (`fibre_chr`, compression +) minus the part already acting when the
/// tendon was stressed (`fibre_at_tension`, compression +; 0 = literal
/// clause).  Never negative.
pub fn sigma_p_715(alpha_ep: f64, fibre_chr: f64, fibre_at_tension: f64) -> f64 {
    alpha_ep * (-(fibre_chr - fibre_at_tension)).max(0.0)
}

/// §7.1.5 σp options (P10b).
pub const TENDON_SIGMA_P: [&str; 2] = [
    "literal: σkt of the full characteristic combination",
    "exclude effects acting at tensioning (self weight at stressing)",
];

impl Default for PscDesignData {
    fn default() -> Self {
        Self {
            members: Vec::new(),
            class: 0,
            precast: false,
            axis: 2,
            env: 1,
            slab: false,
            external: false,
            uls: Vec::new(),
            frequent: Vec::new(),
            quasi: Vec::new(),
            characteristic: Vec::new(),
            deflection: Vec::new(),
            coeffs: CoeffMirror::default(),
            materials: Vec::new(),
            rebar: Vec::new(),
            design_sections: Vec::new(),
            construction_strength: 0.8,
            strength_by_age: true,
            strength_age_cap: 1.0,
            shear_positions: 0,
            diaphragm_half: 0.0,
            shear_extra: Vec::new(),
            checks: CheckSwitches::default(),
            tendon_sigma_p: 0,
            section_basis: design_codes::stage_section::SECTION_BASIS_DEFAULT,
            eff_length_factor: 1.0,
            d60: D60Factors::default(),
        }
    }
}

impl PscDesignData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn member_class(&self) -> MemberClass {
        MemberClass::ALL[self.class.min(3) as usize]
    }
    /// Design material of a model material (stored entry or code values
    /// from the material grade).
    pub fn material_for(&self, model: &EditModel, id: Option<u32>) -> DesignMaterial {
        let id = id.unwrap_or(0);
        if let Some(m) = self.materials.iter().find(|m| m.material == id) {
            return m.clone();
        }
        let fcu = model
            .materials()
            .iter()
            .find(|m| m.id.0 == id)
            .and_then(|m| grade_fcu(&m.grade))
            .unwrap_or(50.0);
        DesignMaterial::code(id, fcu, 1, 1, 0, 1860.0)
    }
    pub fn rebar_for(&self, section: u32) -> Option<&SectionRebar> {
        self.rebar.iter().find(|r| r.section == section)
    }
    /// Design section id of an element.
    pub fn section_of(&self, m: &EditMember) -> Option<u32> {
        self.design_sections
            .iter()
            .find(|(e, _)| *e == m.id.0)
            .map(|(_, s)| *s)
            .or(m.section_id.map(|s| s.0))
    }
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=2).contains(&self.axis) {
            return Err("bending axis must be 1 (local y) or 2 (local z)".into());
        }
        if !(1..=7).contains(&self.env) {
            return Err("environment class must be I…VII".into());
        }
        if !(self.construction_strength > 0.0 && self.construction_strength <= 1.5) {
            return Err("construction strength ratio must be within (0, 1.5]".into());
        }
        if !(self.strength_age_cap > 0.0 && self.strength_age_cap <= 1.5) {
            return Err("βcc cap must be within (0, 1.5]".into());
        }
        if !(self.diaphragm_half.is_finite() && self.diaphragm_half >= 0.0) {
            return Err("diaphragm half-width must be ≥ 0".into());
        }
        if !(self.eff_length_factor.is_finite() && self.eff_length_factor > 0.0) {
            return Err("effective-length factor must be > 0".into());
        }
        if self.shear_positions > 1 {
            return Err("shear position mode must be 0 (auto) or 1 (all ends)".into());
        }
        for m in &self.materials {
            for (n, v) in [
                ("fcu,k", m.fcu_k),
                ("fck", m.fck),
                ("ftk", m.ftk),
                ("fcd", m.fcd),
                ("ftd", m.ftd),
                ("Ec", m.ec),
                ("fpk", m.fpk),
                ("fpd", m.fpd),
                ("Ep", m.ep),
            ] {
                if !(v.is_finite() && v > 0.0) {
                    return Err(trf!(
                        "design material {}: {n} must be > 0",
                        "设计材料 {}：{n} 必须 > 0",
                        m.material
                    ));
                }
            }
        }
        for r in &self.rebar {
            for v in [
                r.top_as,
                r.top_a,
                r.bottom_as,
                r.bottom_a,
                r.asv,
                r.sv,
                r.top_d,
                r.bottom_d,
                r.top_c,
                r.bottom_c,
                r.apv,
                r.sp,
                r.ast1,
                r.astl,
            ] {
                if !(v.is_finite() && v >= 0.0) {
                    return Err(trf!(
                        "rebar of section {}: values must be ≥ 0",
                        "截面 {} 的钢筋：数值必须 ≥ 0",
                        r.section
                    ));
                }
            }
        }
        Ok(())
    }
}

/// Provenance rows of the design material dialog: `[concrete, ftk,
/// prestressing steel]` — verified for table classes / fpk values,
/// partial when interpolated or user-defined.
pub fn material_info(
    table_grade: bool,
    fpk_in_table: bool,
) -> Vec<design_codes::time_dependent::ParamInfo> {
    use design_codes::time_dependent::{ParamInfo, VerificationStatus as V};
    let st = |ok: bool| if ok { V::Verified } else { V::Partial };
    vec![
        ParamInfo {
            key: "concrete",
            label: if table_grade {
                "JTG 3362 Table 3.1.3 / 3.1.4 / 3.1.5"
            } else {
                "between table classes: linear interpolation"
            },
            unit: "MPa",
            default: 0.0,
            status: st(table_grade),
            source: "JTG 3362-2018 Table 3.1.3 (fck, ftk), 3.1.4 (fcd, ftd), 3.1.5 (Ec) — MoT English edition",
        },
        ParamInfo {
            key: "ftk",
            label: "ftk (C40 = 2.40: the English edition prints 2.51, the Chinese original 2.40)",
            unit: "MPa",
            default: 0.0,
            status: if table_grade {
                V::VerifiedSecondary
            } else {
                V::Partial
            },
            source: "JTG 3362-2018 Table 3.1.3; C40 value from the Chinese original (English edition typesetting slip)",
        },
        ParamInfo {
            key: "steel",
            label: if fpk_in_table {
                "Table 3.2.3-2 / 3.2.4"
            } else {
                "fpk not in Table 3.2.3-2: fpd = fpk·1260/1860 (user value)"
            },
            unit: "MPa",
            default: 0.0,
            status: st(fpk_in_table),
            source: "JTG 3362-2018 Table 3.2.3-2 (fpd, f'pd), 3.2.4 (Ep)",
        },
    ]
}

/// `"C50"` → 50.
pub fn grade_fcu(grade: &str) -> Option<f64> {
    let d: String = grade
        .chars()
        .filter(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    d.parse::<f64>().ok().filter(|v| (15.0..=120.0).contains(v))
}

/// Design polygon (mm) of a section shape; `j_end` picks the j shape of a
/// tapered section.  `None` for Value sections.
pub fn design_section(shape: &SectionShape, j_end: bool) -> Option<DesignSection> {
    let shape = match shape {
        SectionShape::Tapered { i, j, .. } => {
            if j_end {
                &**j
            } else {
                &**i
            }
        }
        s => s,
    };
    let sec = shape_section(shape).ok().flatten()?;
    let mm = |l: &[section_properties::Point]| {
        l.iter().map(|p| [p.x * 1e3, p.y * 1e3]).collect::<Vec<_>>()
    };
    Some(DesignSection {
        outer: mm(&sec.outer.vertices),
        holes: sec.holes.iter().map(|h| mm(&h.vertices)).collect(),
    })
}

/// Notional size h = 2A/u (mm) of an element from its section (P9 auto h).
pub fn member_notional_size(model: &EditModel, m: &EditMember, inner_factor: f64) -> Option<f64> {
    let sid = m.section_id?;
    let sec = model.section_prop(sid)?;
    let ds = design_section(&sec.shape, false)?;
    let h = ds.notional_thickness(inner_factor);
    // Variable sections: mean of the two ends (Table C.2.2 note).
    let h = match &sec.shape {
        SectionShape::Tapered { .. } => design_section(&sec.shape, true)
            .map_or(h, |dj| 0.5 * (h + dj.notional_thickness(inner_factor))),
        _ => h,
    };
    h.is_finite().then_some(h)
}

// ── JTG D60 combination generator ───────────────────────────────────────

/// JTG D60-2015 §4.1 combination factors used by the generator.  The
/// code text could not be obtained (2026-12-09): every default is marked
/// **unverified** and is editable.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct D60Factors {
    /// Permanent action (self weight, pavement) γG, unfavourable.
    pub gamma_g: f64,
    /// Creep / shrinkage secondary effects.
    pub gamma_cs: f64,
    /// Prestress (Tendon (CS)) in the basic combination.
    pub gamma_p: f64,
    /// Leading variable action: vehicle γQ1 (lane-load model).
    pub gamma_q1: f64,
    /// Frequent value factor of the vehicle load ψf.
    pub psi_f: f64,
    /// Quasi-permanent value factor of the vehicle load ψq.
    pub psi_q: f64,
}

impl Default for D60Factors {
    fn default() -> Self {
        Self {
            gamma_g: 1.2,
            gamma_cs: 1.0,
            gamma_p: 1.0,
            gamma_q1: 1.4,
            psi_f: 0.7,
            psi_q: 0.4,
        }
    }
}

const SRC_D60_41: &str = "JTG D60-2015 §4.1.5 (basic), §4.1.6 (frequent / quasi-permanent) — code text not available, defaults from secondary memory, NOT verified";

impl D60Factors {
    pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        vec![
            ("gamma_g", &mut self.gamma_g),
            ("gamma_cs", &mut self.gamma_cs),
            ("gamma_p", &mut self.gamma_p),
            ("gamma_q1", &mut self.gamma_q1),
            ("psi_f", &mut self.psi_f),
            ("psi_q", &mut self.psi_q),
        ]
    }
    pub fn provenance() -> Vec<design_codes::time_dependent::ParamInfo> {
        use design_codes::time_dependent::{ParamInfo, VerificationStatus as V};
        let d = Self::default();
        let p = |key, label, default| ParamInfo {
            key,
            label,
            unit: "",
            default,
            status: V::Unverified,
            source: SRC_D60_41,
        };
        vec![
            p("gamma_g", "γG 永久作用（不利）", d.gamma_g),
            p("gamma_cs", "收缩徐变作用分项系数", d.gamma_cs),
            p("gamma_p", "预加力分项系数", d.gamma_p),
            p("gamma_q1", "γQ1 汽车荷载（车道荷载）", d.gamma_q1),
            p("psi_f", "ψf 汽车荷载频遇值系数", d.psi_f),
            p("psi_q", "ψq 汽车荷载准永久值系数", d.psi_q),
        ]
    }
}

/// Generate JTG D60 basic / frequent / quasi-permanent / characteristic /
/// deflection combinations (one set per moving-load case) and assign them
/// to the PSC design roles.  Permanent actions: the CS cases (with
/// stages) or the static cases with self weight.  Re-running replaces the
/// terms of combinations with the same names.  Returns the number of
/// combinations written.
pub fn generate_d60(model: &mut EditModel) -> Result<usize, String> {
    use crate::edit_model::{ComboTerm, LoadCaseId};
    use crate::moving::DynTerm;
    let f = model.loads().psc.d60;
    let staged = !model.construction().stages.is_empty();
    let perm_static: Vec<LoadCaseId> = if staged {
        Vec::new()
    } else {
        model
            .load_cases()
            .iter()
            .filter(|c| c.self_weight)
            .map(|c| c.id)
            .collect()
    };
    if !staged && perm_static.is_empty() {
        return Err(
            "No permanent action: define construction stages or a load case with self weight"
                .into(),
        );
    }
    let mv: Vec<(u32, String)> = model
        .loads()
        .moving
        .cases
        .iter()
        .map(|c| (c.id, c.name.clone()))
        .collect();
    let cs = |id: u32, factor: f64| DynTerm {
        source: DynSource::Cs,
        id,
        factor,
    };
    let perm_dyn = |g: f64, with_p: bool, gp: f64| -> Vec<DynTerm> {
        if !staged {
            return Vec::new();
        }
        let mut v = vec![cs(0, g), cs(2, f.gamma_cs), cs(3, f.gamma_cs), cs(4, g)];
        if with_p {
            v.push(cs(1, gp));
        }
        v
    };
    // (name, static factor, dyn terms, vehicle factor, role)
    type Spec = (String, f64, Vec<DynTerm>, Option<(u32, f64)>, u8);
    let mut specs: Vec<Spec> = Vec::new();
    let vehicles: Vec<Option<(u32, String)>> = if mv.is_empty() {
        vec![None]
    } else {
        mv.into_iter().map(Some).collect()
    };
    for v in &vehicles {
        let tag = v.as_ref().map_or(String::new(), |(_, n)| format!(" {n}"));
        let id = v.as_ref().map(|(i, _)| *i);
        specs.push((
            format!("D60 ULS{tag}"),
            f.gamma_g,
            perm_dyn(f.gamma_g, true, f.gamma_p),
            id.map(|i| (i, f.gamma_q1)),
            0,
        ));
        specs.push((
            format!("D60 FRQ{tag}"),
            1.0,
            perm_dyn(1.0, true, 1.0),
            id.map(|i| (i, f.psi_f)),
            1,
        ));
        specs.push((
            format!("D60 QP{tag}"),
            1.0,
            perm_dyn(1.0, true, 1.0),
            id.map(|i| (i, f.psi_q)),
            2,
        ));
        specs.push((
            format!("D60 CHR{tag}"),
            1.0,
            perm_dyn(1.0, true, 1.0),
            id.map(|i| (i, 1.0)),
            3,
        ));
        if let Some(i) = id {
            specs.push((
                format!("D60 DEF{tag}"),
                0.0,
                Vec::new(),
                Some((i, f.psi_f)),
                4,
            ));
        }
    }
    let mut roles: [Vec<u32>; 5] = Default::default();
    let n = specs.len();
    for (name, sf, mut dyn_terms, veh, role) in specs {
        let id = match model.combinations().iter().find(|c| c.name == name) {
            Some(c) => c.id,
            None => model.add_load_combination(&name).map_err(|e| e.message())?,
        };
        let terms: Vec<ComboTerm> = if sf > 0.0 {
            perm_static
                .iter()
                .map(|&case| ComboTerm { case, factor: sf })
                .collect()
        } else {
            Vec::new()
        };
        model
            .set_combination_terms(id, terms)
            .map_err(|e| e.message())?;
        if let Some((i, k)) = veh {
            dyn_terms.push(DynTerm {
                source: DynSource::Moving,
                id: i,
                factor: k,
            });
        }
        model
            .edit_loads(|l| {
                l.combos.retain(|c| c.combo != id.0);
                l.combos.push(crate::loads::ComboExt {
                    combo: id.0,
                    kind: crate::loads::ComboKind::Add,
                    sub: Vec::new(),
                    dyn_terms,
                });
            })
            .map_err(|e| e.message())?;
        roles[role as usize].push(id.0);
    }
    model
        .edit_loads(|l| {
            let p = &mut l.psc;
            p.uls = roles[0].clone();
            p.frequent = roles[1].clone();
            p.quasi = roles[2].clone();
            p.characteristic = roles[3].clone();
            p.deflection = roles[4].clone();
        })
        .map_err(|e| e.message())?;
    Ok(n)
}

/// P9 demo: the P8 staged 30+40+30 m girder designed with a single-cell
/// PSC box (design section), rebar, C50 design values and the D60
/// combinations.
/// Torsion / eccentric demo: 400×600 cantilever column, L = 4 m, tip
/// axial compression 1800 kN + vertical/lateral loads + 80 kN·m torque
/// (screenshot scenario + integration test fixture).
pub fn psc_column_demo() -> EditModel {
    use crate::edit_model::{ComboTerm, NodalLoadSpec, SupportSpec};
    use crate::properties::UserShape;
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).expect("node");
    let b = m.add_node(4.0, 0.0, 0.0).expect("node");
    let e = m.add_member(a, b).expect("member");
    let sid = m
        .add_section(
            "COL 400x600",
            SectionShape::User(UserShape::SolidRect { b: 0.4, h: 0.6 }),
        )
        .expect("section");
    m.assign_properties(&[e], None, Some(sid)).expect("assign");
    m.set_support(a, SupportSpec::fixed()).expect("support");
    let case = m.add_load_case("ULS").expect("case");
    m.set_nodal_load(
        b,
        NodalLoadSpec {
            fx: -1.8e6,
            fy: 50e3,
            fz: -200e3,
            mx: 80e3,
            my: 0.0,
            mz: 0.0,
        },
    )
    .expect("load");
    let combo = m.add_load_combination("ULS1").expect("combo");
    m.set_combination_terms(combo, vec![ComboTerm { case, factor: 1.0 }])
        .expect("terms");
    m.edit_loads(|l| {
        l.psc.members = vec![e.0];
        l.psc.class = 3; // RC
        l.psc.uls = vec![combo.0];
        l.psc.rebar = vec![SectionRebar {
            section: sid.0,
            top_as: 1500.0,
            bottom_as: 1500.0,
            asv: 226.0,
            sv: 150.0,
            ..Default::default()
        }];
        l.psc.checks.crack = false;
        l.psc.checks.principal = false;
        l.psc.checks.stress = false;
        l.psc.checks.construction = false;
        l.psc.checks.crack_width = false;
        l.psc.checks.deflection = false;
    })
    .expect("psc data");
    m
}

pub fn p9_demo_bridge() -> EditModel {
    p9_demo_bridge_with(true)
}

/// The P9 demo; `continuity` adds the pier-top continuity tendons C1 / C2
/// (20 m long over the piers at 30 m and 70 m, e = +0.85 m above the
/// centroid at the pier) stressed in a stage after the three spans.
pub fn p9_demo_bridge_with(continuity: bool) -> EditModel {
    use crate::properties::{PscKind, PscParams};
    let mut m = crate::stage::p8_demo_bridge();
    if continuity {
        let span = |m: &EditModel, a: f64, b: f64| -> Vec<u32> {
            m.members()
                .iter()
                .filter(|e| {
                    let xi = m.node(e.node_i).unwrap().x;
                    xi >= a - 1e-6 && xi < b - 1e-6
                })
                .map(|e| e.id.0)
                .collect()
        };
        let (c1, c2) = (span(&m, 20.0, 40.0), span(&m, 60.0, 80.0));
        m.edit_loads(|l| {
            let c = &mut l.stage;
            for (n, ids) in [("C1", c1), ("C2", c2)] {
                c.tendons
                    .profiles
                    .push(crate::prestress_data::TendonProfileDef {
                        name: n.into(),
                        property: "15.2-19 x4".into(),
                        members: ids,
                        axis: 2,
                        points: vec![[0.0, 0.0], [10.0, 0.85], [20.0, 0.0]],
                        jacking: 2,
                        ..Default::default()
                    });
            }
            let at = c.stages.len() - 1;
            c.stages.insert(
                at,
                crate::stage::StageDef {
                    name: "CS3b continuity".into(),
                    duration: 7.0,
                    tendons_on: vec!["C1".into(), "C2".into()],
                    ..Default::default()
                },
            );
        })
        .expect("continuity tendons");
    }
    // The P7/P8 demo members already use the Civil NX axes (β = 0, local z
    // up): vertical bending is My / Vz, so the design axis is local z.
    let sid = m
        .add_section(
            "Box 2.5 m",
            SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
        )
        .expect("box section");
    let mid = m.materials()[0].id.0;
    let members: Vec<u32> = m.members().iter().map(|x| x.id.0).collect();
    m.edit_loads(|l| {
        // P10 follow-up: a sensible demo design.  σcon = 0.72fpk (JTG 3362
        // §6.1.3 allows ≤ 0.75fpk): with only ~14 % losses 0.75fpk left
        // σpe ≈ 0.65fpk before any live-load increment, so §7.1.5 failed
        // at every tendon apex / pier (14 → 18 NG with C1/C2).  Bottom
        // A's 14 000 mm² gives ρ = 0.21 % ≥ 0.2 % (§7.2.8) for the 7-day
        // CS2 bottom tension.  The P8 demo itself is unchanged.
        for t in &mut l.stage.tendons.properties {
            t.con_ratio = 0.72;
        }
        let p = &mut l.psc;
        p.members = members.clone();
        p.class = 1; // Type A
        p.design_sections = members.iter().map(|&e| (e, sid.0)).collect();
        p.materials
            .push(DesignMaterial::code(mid, 50.0, 1, 1, 0, 1860.0));
        p.rebar.push(SectionRebar {
            section: sid.0,
            top_as: 24_000.0,
            top_a: 60.0,
            top_d: 16.0,
            top_c: 40.0,
            bottom_as: 14_000.0,
            bottom_a: 60.0,
            bottom_d: 16.0,
            bottom_c: 40.0,
            asv: 4.0 * 201.1,
            sv: 150.0,
            ..Default::default()
        });
    })
    .expect("psc data");
    generate_d60(&mut m).expect("D60 combinations");
    m
}

// ── Results ─────────────────────────────────────────────────────────────

/// Check kinds (one result table per [`PscCheck::table`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PscCheck {
    Flexure,
    Shear,
    ShearSection,
    Torsion,
    TorsionSection,
    ShearTorsion,
    TorsionMinStirrup,
    TorsionMinLong,
    EccentricCompression,
    EccentricTension,
    AxialStability,
    AxialTension,
    BiaxialEccentric,
    CrackNormal,
    CrackNormalLong,
    Decompression,
    PrincipalTension,
    Compression,
    PrincipalCompression,
    TendonStress,
    ConstructionCompression,
    ConstructionTension,
    CrackWidth,
    Deflection,
}

impl PscCheck {
    pub const fn label(self) -> &'static str {
        match self {
            PscCheck::Flexure => "Flexural strength (5.2.2-5.2.4)",
            PscCheck::Shear => "Shear strength (5.2.9)",
            PscCheck::ShearSection => "Section size (5.2.11)",
            PscCheck::Torsion => "Torsion strength (5.5, partial)",
            PscCheck::TorsionSection => "Shear-torsion section size (5.5, partial)",
            PscCheck::ShearTorsion => "Shear-torsion interaction (5.5, partial)",
            PscCheck::TorsionMinStirrup => "Torsion stirrup minimum (partial)",
            PscCheck::TorsionMinLong => "Torsion longitudinal minimum (partial)",
            PscCheck::EccentricCompression => "Eccentric compression N-M (5.3, partial)",
            PscCheck::EccentricTension => "Eccentric tension N-M (partial)",
            PscCheck::AxialStability => "Axial compression stability (partial)",
            PscCheck::AxialTension => "Axial tension (partial)",
            PscCheck::BiaxialEccentric => "Biaxial eccentric compression (partial)",
            PscCheck::CrackNormal => "Normal-section crack (6.3.1, frequent)",
            PscCheck::CrackNormalLong => "Normal-section crack (6.3.1, quasi-permanent)",
            PscCheck::Decompression => "No decompression under self weight (Type B)",
            PscCheck::PrincipalTension => "Principal tension (6.3.1-2, 6.3.3)",
            PscCheck::Compression => "Concrete compression (7.1.5)",
            PscCheck::PrincipalCompression => "Principal compression (7.1.6)",
            PscCheck::TendonStress => "Tendon stress (7.1.5)",
            PscCheck::ConstructionCompression => "Construction compression (7.2.8)",
            PscCheck::ConstructionTension => "Construction tension (7.2.8)",
            PscCheck::CrackWidth => "Crack width (6.4.3)",
            PscCheck::Deflection => "Long-term deflection (6.5.3)",
        }
    }
    /// Table group: 0 flexure, 1 shear/torsion, 2 crack resistance, 3
    /// service stresses, 4 construction, 5 crack width, 6 deflection,
    /// 7 axial / eccentric.
    pub const fn table(self) -> u8 {
        match self {
            PscCheck::Flexure => 0,
            PscCheck::Shear
            | PscCheck::ShearSection
            | PscCheck::Torsion
            | PscCheck::TorsionSection
            | PscCheck::ShearTorsion
            | PscCheck::TorsionMinStirrup
            | PscCheck::TorsionMinLong => 1,
            PscCheck::EccentricCompression
            | PscCheck::EccentricTension
            | PscCheck::AxialStability
            | PscCheck::AxialTension
            | PscCheck::BiaxialEccentric => 7,
            PscCheck::CrackNormal
            | PscCheck::CrackNormalLong
            | PscCheck::Decompression
            | PscCheck::PrincipalTension => 2,
            PscCheck::Compression | PscCheck::PrincipalCompression | PscCheck::TendonStress => 3,
            PscCheck::ConstructionCompression | PscCheck::ConstructionTension => 4,
            PscCheck::CrackWidth => 5,
            PscCheck::Deflection => 6,
        }
    }
}

/// One result row: `demand ≤ capacity`.
#[derive(Debug, Clone, PartialEq)]
pub struct PscRow {
    pub member: u32,
    /// "I", "J" or "Span".
    pub part: &'static str,
    pub check: PscCheck,
    /// Sign / position tag (e.g. "+M", "-M", "top", "bottom").
    pub tag: String,
    pub load: String,
    pub demand: f64,
    pub capacity: f64,
    pub unit: &'static str,
    /// Additional NG condition (e.g. x > ξb·h0).
    pub extra_ng: Option<String>,
    pub detail: String,
}

impl PscRow {
    pub fn ratio(&self) -> f64 {
        pd::Check {
            demand: self.demand,
            capacity: self.capacity,
        }
        .ratio()
    }
    pub fn ok(&self) -> bool {
        self.extra_ng.is_none()
            && pd::Check {
                demand: self.demand,
                capacity: self.capacity,
            }
            .ok()
    }
}

/// N–M interaction curve of one element end / moment sign, with the
/// ULS demand points checked against it (kN, kN·m).
#[derive(Debug, Clone, PartialEq)]
pub struct InteractionCurve {
    pub member: u32,
    pub part: &'static str,
    pub sagging: bool,
    /// Curve points (Nc kN compression +, M kN·m).
    pub points: Vec<(f64, f64)>,
    /// Demand points (Nc, η·M) of the ULS combinations.
    pub demands: Vec<(f64, f64)>,
}

/// Result of [`run`].
#[derive(Debug, Clone, Default)]
pub struct PscResults {
    pub rows: Vec<PscRow>,
    pub warnings: Vec<String>,
    pub interaction: Vec<InteractionCurve>,
}

impl PscResults {
    /// Governing ratio per element (NG rows count as ≥ 1).
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.member_ratios_for(None)
    }

    /// Governing ratio per element over one table group (`None` = all).
    pub fn member_ratios_for(&self, group: Option<u8>) -> HashMap<u32, f64> {
        let mut m: HashMap<u32, f64> = HashMap::new();
        for r in self
            .rows
            .iter()
            .filter(|r| group.is_none_or(|g| r.check.table() == g))
        {
            let mut q = r.ratio();
            if !r.ok() {
                q = q.max(1.0 + 1e-9);
            }
            if !q.is_finite() {
                q = 9.99;
            }
            let e = m.entry(r.member).or_insert(0.0);
            *e = e.max(q);
        }
        m
    }
    pub fn n_ng(&self) -> usize {
        self.rows.iter().filter(|r| !r.ok()).count()
    }

    /// Markdown design report (placeholder layout).
    pub fn report_markdown(&self, data: &PscDesignData) -> String {
        let mut s = String::new();
        s.push_str("# PSC Design Report (JTG 3362-2018)\n\n");
        s.push_str(&format!(
            "- Member class: {}\n- {}\n- Environment class: {}\n- γ0 = {}\n- Checks: {} rows, {} NG\n\n",
            data.member_class().label(),
            if data.precast { "Precast" } else { "Cast-in-place / segmental" },
            ["I", "II", "III", "IV", "V", "VI", "VII"][(data.env.clamp(1, 7) - 1) as usize],
            data.coeffs.gamma0,
            self.rows.len(),
            self.n_ng()
        ));
        for w in &self.warnings {
            s.push_str(&format!("> {w}\n"));
        }
        let titles = [
            "Flexural strength",
            "Shear strength",
            "Crack resistance",
            "Service stresses",
            "Construction stresses",
            "Crack width",
            "Deflection",
            "Axial / eccentric compression and tension",
        ];
        for (t, title) in titles.iter().enumerate() {
            let rows: Vec<&PscRow> = self
                .rows
                .iter()
                .filter(|r| r.check.table() == t as u8)
                .collect();
            if rows.is_empty() {
                continue;
            }
            s.push_str(&format!("\n## {title}\n\n| Elem | Part | Check | Tag | Load | Demand | Capacity | Unit | Ratio | Result |\n|---|---|---|---|---|---|---|---|---|---|\n"));
            for r in rows {
                s.push_str(&format!(
                    "| {} | {} | {} | {} | {} | {:.4} | {:.4} | {} | {:.3} | {} |\n",
                    r.member,
                    r.part,
                    crate::i18n::tr(r.check.label()),
                    r.tag,
                    r.load,
                    r.demand,
                    r.capacity,
                    r.unit,
                    r.ratio(),
                    if r.ok() { "OK" } else { "NG" }
                ));
            }
        }
        if !self.interaction.is_empty() {
            s.push_str("\n## N-M interaction curves\n\n");
            for c in &self.interaction {
                let nmax = c
                    .points
                    .iter()
                    .map(|p| p.0)
                    .fold(f64::NEG_INFINITY, f64::max);
                let nmin = c.points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let mmax = c.points.iter().map(|p| p.1.abs()).fold(0.0, f64::max);
                s.push_str(&format!(
                    "- Elem {} {} ({}): Nc {:.0}…{:.0} kN, max |M| {:.0} kN·m, {} demand point(s): {}\n",
                    c.member,
                    c.part,
                    if c.sagging { "+M" } else { "-M" },
                    nmin,
                    nmax,
                    mmax,
                    c.demands.len(),
                    c.demands
                        .iter()
                        .map(|(n, m)| format!("({n:.0}, {m:.0})"))
                        .collect::<Vec<_>>()
                        .join(" ")
                ));
            }
        }
        s.push_str("\n_Placeholder report: layout and wording follow later rounds._\n");
        s
    }
}

// ── Force extraction ────────────────────────────────────────────────────

/// Section forces at an element end in design units: `(Nc` compression
/// positive N, `M` sagging positive N·mm, `V` with dM/dx = V, N).
fn end_forces(
    r: &FrameAnalysisResult3D,
    mi: usize,
    j_end: bool,
    axis: u8,
) -> Option<(f64, f64, f64)> {
    end_forces_full(r, mi, j_end, axis).map(|f| (f.0, f.1, f.2))
}

/// Full section forces: `(Nc, M, V, T, M_other)` — torque T (N·mm,
/// internal sign) and the moment about the other bending axis (N·mm).
fn end_forces_full(
    r: &FrameAnalysisResult3D,
    mi: usize,
    j_end: bool,
    axis: u8,
) -> Option<(f64, f64, f64, f64, f64)> {
    let g = r.member_end_forces.get(mi)?;
    let (n, vy, vz, mx, my, mz) = if j_end {
        (g[6], -g[7], -g[8], g[9], g[10], g[11])
    } else {
        (-g[0], g[1], g[2], -g[3], -g[4], -g[5])
    };
    Some(if axis == 2 {
        (-n, -my * 1e3, vz, mx * 1e3, mz * 1e3)
    } else {
        (-n, mz * 1e3, vy, mx * 1e3, -my * 1e3)
    })
}

/// A labelled force state.
#[derive(Debug, Clone)]
struct ForceSet {
    label: String,
    nc: f64,
    m: f64,
    v: f64,
    /// Torque (N·mm) and other-axis moment (N·mm).
    t: f64,
    m_other: f64,
}

/// Tendon at an element end.
#[derive(Debug, Clone, Copy)]
struct TendonAt {
    ap: f64,
    /// Eccentricity (mm, signed along the bending axis) and slope de/dx.
    e: f64,
    slope: f64,
    sigma_pe: f64,
    fpk: f64,
    ep: f64,
    /// Duct diameter (mm).
    duct_d: f64,
    /// Stage in which the tendon is stressed (P10b, §7.1.5 option).
    stage: Option<usize>,
}

/// Role sets of one combination (max / min sides), the Tendon (CS) term
/// removed.
#[allow(clippy::too_many_arguments)]
fn combo_sets(
    model: &EditModel,
    an: &AnalysisResult,
    ids: &[u32],
    tendon: Option<&FrameAnalysisResult3D>,
    mi: usize,
    j_end: bool,
    axis: u8,
    warn: &mut Vec<String>,
) -> Vec<ForceSet> {
    let mut out = Vec::new();
    for &id in ids {
        let Some(c) = an.combinations.iter().find(|c| c.combination.0 == id) else {
            warn.push(trf!(
                "combination {id} has no result",
                "荷载组合 {id} 没有结果"
            ));
            continue;
        };
        let f_tendon: f64 = model
            .loads()
            .combo(id)
            .map(|e| {
                e.dyn_terms
                    .iter()
                    .filter(|t| t.source == DynSource::Cs && t.id == 1)
                    .map(|t| t.factor)
                    .sum()
            })
            .unwrap_or(0.0);
        let tp = tendon
            .and_then(|t| end_forces_full(t, mi, j_end, axis))
            .unwrap_or((0.0, 0.0, 0.0, 0.0, 0.0));
        let mut push = |r: &FrameAnalysisResult3D, side: &str| {
            if let Some((nc, m, v, t, mo)) = end_forces_full(r, mi, j_end, axis) {
                out.push(ForceSet {
                    label: format!("{}{side}", c.name),
                    nc: nc - f_tendon * tp.0,
                    m: m - f_tendon * tp.1,
                    v: v - f_tendon * tp.2,
                    t: t - f_tendon * tp.3,
                    m_other: mo - f_tendon * tp.4,
                });
            }
        };
        match &c.min {
            Some(mn) => {
                push(&c.result, " (max)");
                push(mn, " (min)");
            }
            None => push(&c.result, ""),
        }
    }
    out
}

/// Elastic section properties `(prestress, service actions,
/// construction actions)` for the §6.1.5 basis (see
/// [`PscDesignData::section_basis`]).  Falls back to gross with a warning.
#[allow(clippy::too_many_arguments)]
fn stage_bases(
    basis: u8,
    ds: &pd::DesignSection,
    g: &pd::GrossProps,
    tendons: &[TendonAt],
    rb: &SectionRebar,
    dm: &DesignMaterial,
    eid: u32,
    warn: &mut Vec<String>,
) -> (pd::GrossProps, pd::GrossProps, pd::GrossProps) {
    if basis == 0 {
        return (*g, *g, *g);
    }
    let ducts: Vec<sst::DuctAt> = tendons
        .iter()
        .map(|t| sst::DuctAt {
            y: g.yc + t.e,
            d: t.duct_d,
            ap: t.ap,
            alpha_ep: t.ep / dm.ec,
        })
        .collect();
    let aes = dm.rebar_grade().es() / dm.ec;
    let rebar = [
        sst::RebarAt {
            y: g.y_top - rb.top_a,
            area: rb.top_as,
            alpha_es: aes,
        },
        sst::RebarAt {
            y: g.y_bot + rb.bottom_a,
            area: rb.bottom_as,
            alpha_es: aes,
        },
    ];
    let get = |transformed: bool, warn: &mut Vec<String>| match sst::stage_props(
        ds,
        &ducts,
        &rebar,
        transformed,
    ) {
        Ok(p) => {
            if p.ducts_algebraic > 0 {
                let w = trf!(
                    "element {eid}: {} duct(s) deducted algebraically (no room in the outline at their height)",
                    "单元 {eid}：{} 个孔道按代数扣除（其高度处轮廓内放不下）",
                    p.ducts_algebraic
                );
                if !warn.contains(&w) {
                    warn.push(w);
                }
            }
            p.props
        }
        Err(e) => {
            warn.push(trf!(
                "element {eid}: net/transformed section failed ({e}) — gross used",
                "单元 {eid}：净/换算截面计算失败（{e}）— 采用毛截面"
            ));
            *g
        }
    };
    match basis {
        1 => {
            let n = get(false, warn);
            (n, n, n)
        }
        2 => {
            let t = get(true, warn);
            (t, t, t)
        }
        _ => {
            let n = get(false, warn);
            let t = get(true, warn);
            (n, t, n)
        }
    }
}

/// Steel for a moment sign (`sag` = bottom in tension).
fn steel_for(
    g: &pd::GrossProps,
    rb: &SectionRebar,
    dm: &DesignMaterial,
    tendons: &[TendonAt],
    sigma_p: &dyn Fn(f64) -> f64,
    sag: bool,
) -> SectionSteel {
    let (as_t, a_s, as_c, a_s_c) = if sag {
        (rb.bottom_as, rb.bottom_a, rb.top_as, rb.top_a)
    } else {
        (rb.top_as, rb.top_a, rb.bottom_as, rb.bottom_a)
    };
    let (mut apt, mut apt_a, mut apc, mut apc_a, mut s0c) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let alpha = dm.ep / dm.ec;
    for t in tendons {
        let y = g.yc + t.e;
        let tension_side = if sag { t.e < 0.0 } else { t.e > 0.0 };
        if tension_side {
            apt += t.ap;
            apt_a += t.ap * if sag { y - g.y_bot } else { g.y_top - y };
        } else {
            apc += t.ap;
            apc_a += t.ap * if sag { g.y_top - y } else { y - g.y_bot };
            // σ'p0 = σpe + αEp·σpc at the tendon (6.1.5-5).
            s0c += t.ap * (t.sigma_pe + alpha * sigma_p(y));
        }
    }
    SectionSteel {
        as_t,
        a_s,
        as_c,
        a_s_c,
        ap_t: apt,
        a_p: if apt > 0.0 { apt_a / apt } else { 0.0 },
        ap_c: apc,
        a_p_c: if apc > 0.0 { apc_a / apc } else { 0.0 },
        sigma_p0_c: if apc > 0.0 { s0c / apc } else { 0.0 },
        rebar: dm.rebar_grade(),
        tendon: dm.tendon_steel(),
        fpd: dm.fpd,
        fpd_c: dm.fpd_c,
    }
}

/// Keep the governing (largest ratio, NG first) row per key.
fn keep_max(rows: &mut Vec<PscRow>, cand: Vec<PscRow>) {
    let mut best: Vec<PscRow> = Vec::new();
    for r in cand {
        match best
            .iter_mut()
            .find(|b| b.tag == r.tag && b.check == r.check)
        {
            Some(b) => {
                let worse = (!r.ok() && b.ok()) || (r.ok() == b.ok() && r.ratio() > b.ratio());
                if worse {
                    *b = r;
                }
            }
            None => best.push(r),
        }
    }
    rows.extend(best);
}

// ── §5.2.8 shear-check positions ─────────────────────────────────────────

/// One §5.2.8 position snapped to an element end of the design chain.
#[derive(Debug, Clone, PartialEq)]
pub struct ShearPosition {
    /// Clause item, e.g. "1-1) h/2 from end support".
    pub kind: String,
    /// Target station along the design chain (m).
    pub target: f64,
    /// Element end used (`member`, j-end?) and its station (m).
    pub member: u32,
    pub j_end: bool,
    pub station: f64,
}

/// Generated §5.2.8 positions and the (design-element index, end J?) pairs
/// they map to.
pub type ShearPositionSet = (Vec<ShearPosition>, Vec<(usize, bool)>);

/// §5.2.8 positions of the design chain and the element ends *inside* the
/// support zones (closer to a support centreline than its check position),
/// which the clause does not check.  Clause items implemented: 1-1 (h/2 from
/// end supports), 2-1 (diaphragm edge, `diaphragm_half`), 2-3 (h/2 also at
/// interior supports), 1-5 / 2-2 / 1-4 (section changes: web width, depth,
/// stirrups per section — element boundaries with a different section).
/// Not modelled (partial): 1-2 bent-up bars, 1-3 anchorage end of tension
/// bars.  Positions snap to the nearest element end between the support
/// centreline and the clause position (conservative); the offset is
/// reported so the user can divide elements to hit the position exactly.
pub fn shear_positions(
    model: &EditModel,
    data: &PscDesignData,
) -> Result<ShearPositionSet, String> {
    use structural_analysis::Dof3D;
    let ids: Vec<MemberId> = data.members.iter().map(|&m| MemberId(m)).collect();
    let chain = model.member_chain(&ids).map_err(|e| format!("{e:?}"))?;
    // Element ends with their station along the chain.
    let mut ends: Vec<(usize, bool, f64, f64)> = Vec::new(); // (mi, j_end, x, element mid x)
    let mut nodes: Vec<(u32, f64, Option<u32>)> = Vec::new(); // (node, x, section of the element after)
    let mut x = 0.0;
    let mut secs: Vec<Option<u32>> = Vec::new();
    for (k, &(id, forward)) in chain.iter().enumerate() {
        let rev = !forward;
        let mi = model.member_index(id).ok_or("chain element missing")?;
        let m = &model.members()[mi];
        let l = model.member_length(id).unwrap_or(0.0);
        let (n0, n1) = if rev {
            (m.node_j.0, m.node_i.0)
        } else {
            (m.node_i.0, m.node_j.0)
        };
        ends.push((mi, rev, x, x + l / 2.0));
        ends.push((mi, !rev, x + l, x + l / 2.0));
        if k == 0 {
            nodes.push((n0, x, None));
        }
        nodes.push((n1, x + l, None));
        secs.push(data.section_of(m));
        x += l;
    }
    let depth_at = |mi: usize| -> f64 {
        let m = &model.members()[mi];
        data.section_of(m)
            .and_then(|s| model.section_prop(SectionId(s)))
            .and_then(|sp| design_section(&sp.shape, false))
            .map(|d| d.gross().h() / 1e3)
            .unwrap_or(0.0)
    };
    let supports: Vec<f64> = nodes
        .iter()
        .filter(|(n, _, _)| {
            model
                .support(crate::edit_model::NodeId(*n))
                .is_some_and(|s| s.dof(Dof3D::Uz).is_some())
        })
        .map(|(_, x, _)| *x)
        .collect();
    let mut pos = Vec::new();
    let mut skip = Vec::new();
    let (xmin, xmax) = (
        supports.iter().copied().fold(f64::INFINITY, f64::min),
        supports.iter().copied().fold(f64::NEG_INFINITY, f64::max),
    );
    let tol = 1e-6;
    // Snap to the element end nearest the target on the support side
    // (between the support centreline and the target: conservative).
    let nearest = |target: f64, ends: &[(usize, bool, f64, f64)], side: f64, s: f64| {
        ends.iter()
            .filter(|e| {
                (e.2 - s) * side >= -tol && (e.2 - target) * side <= tol && (e.3 - s) * side > 0.0
            })
            .min_by(|a, b| (a.2 - target).abs().total_cmp(&(b.2 - target).abs()))
            .copied()
    };
    for &s in &supports {
        let end_support = (s - xmin).abs() < tol || (s - xmax).abs() < tol;
        let mi = ends
            .iter()
            .min_by(|a, b| (a.2 - s).abs().total_cmp(&(b.2 - s).abs()))
            .map(|e| e.0)
            .unwrap_or(0);
        let h = depth_at(mi);
        let zone = if end_support {
            h / 2.0
        } else {
            (h / 2.0).max(data.diaphragm_half)
        };
        for side in [-1.0f64, 1.0] {
            // End supports: only the side into the span.
            if end_support
                && ((side < 0.0 && (s - xmin).abs() < tol)
                    || (side > 0.0 && (s - xmax).abs() < tol))
            {
                continue;
            }
            let mut items = vec![(
                if end_support {
                    "1-1) h/2 from end support"
                } else {
                    "2-3) h/2 from interior support"
                },
                h / 2.0,
            )];
            if !end_support && data.diaphragm_half > 0.0 {
                items.push(("2-1) diaphragm edge", data.diaphragm_half));
            }
            for (kind, d) in items {
                let target = s + side * d;
                if let Some(e) = nearest(target, &ends, side, s) {
                    pos.push(ShearPosition {
                        kind: kind.into(),
                        target,
                        member: model.members()[e.0].id.0,
                        j_end: e.1,
                        station: e.2,
                    });
                }
            }
            for e in &ends {
                let d = (e.2 - s) * side;
                if d > -tol && d < zone - tol && (e.3 - s) * side > 0.0 {
                    skip.push((e.0, e.1));
                }
            }
        }
    }
    // Section changes along the chain (web width / depth / stirrup data).
    for k in 1..secs.len() {
        if secs[k] != secs[k - 1] {
            let e = ends[2 * k];
            pos.push(ShearPosition {
                kind: "1-4/1-5/2-2) section change".into(),
                target: e.2,
                member: model.members()[e.0].id.0,
                j_end: e.1,
                station: e.2,
            });
        }
    }
    // Snapped positions are never skipped; manual additions neither.
    skip.retain(|(mi, j)| {
        let id = model.members()[*mi].id.0;
        !pos.iter().any(|p| p.member == id && p.j_end == *j)
            && !data.shear_extra.contains(&(id, *j))
    });
    skip.sort_unstable();
    skip.dedup();
    Ok((pos, skip))
}

// ── Run ─────────────────────────────────────────────────────────────────

/// Run every enabled check for every design element end.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<PscResults, String> {
    let data = &model.loads().psc;
    data.validate()?;
    if data.members.is_empty() {
        return Err("No design elements: select elements in Design Position / Parameters".into());
    }
    let c = data.coeffs.to_crate();
    let class = data.member_class();
    let axis = data.axis;
    let mut res = PscResults::default();
    let stages = an.stages.as_ref();
    let tendon_cs = stages.and_then(|s| s.cs_cases.get(1)).map(|(_, r)| r);
    let dead_cs = stages.and_then(|s| s.cs_cases.first()).map(|(_, r)| r);
    if class != MemberClass::Rc && tendon_cs.is_none() {
        res.warnings.push("No construction-stage result: prestress (σpc, Mp2, tendons) is taken as zero — define stages and tendons (P8) for a PSC design".into());
    }
    for (role, ids) in [
        ("ULS", &data.uls),
        ("frequent", &data.frequent),
        ("quasi-permanent", &data.quasi),
        ("characteristic", &data.characteristic),
    ] {
        if ids.is_empty() {
            res.warnings.push(trf!(
                "No {role} combination assigned: those checks are skipped",
                "未指定{role}组合：跳过相关验算"
            ));
        }
    }
    // §5.2.8 positions.
    let (positions, shear_skip) = if data.shear_positions == 0 {
        match shear_positions(model, data) {
            Ok(v) => v,
            Err(e) => {
                res.warnings.push(trf!(
                    "§5.2.8 positions not generated ({e}): shear checked at every element end",
                    "§5.2.8 验算位置未生成 ({e})：在每个单元端部验算抗剪"
                ));
                (Vec::new(), Vec::new())
            }
        }
    } else {
        (Vec::new(), Vec::new())
    };
    if data.shear_positions == 0 && !positions.is_empty() {
        res.warnings.push("§5.2.8: bent-up bar (1-2) and anchorage-end (1-3) positions are not modelled — add them as manual shear positions".into());
    }
    // Tendons per element end.
    let cs = model.construction();
    let mut tendons_at: HashMap<(usize, bool), Vec<TendonAt>> = HashMap::new();
    if let Some(st) = stages {
        for p in &cs.tendons.profiles {
            if p.axis != axis {
                continue;
            }
            let (Ok(geo), Ok(prof), Some(prop)) = (
                crate::prestress_data::chain_geometry(model, p),
                p.crate_profile(),
                cs.tendons.property(&p.property),
            ) else {
                continue;
            };
            let rows: Vec<_> = st
                .tendon_losses
                .iter()
                .filter(|r| r.tendon == p.name)
                .collect();
            let sig_at = |x: f64| -> f64 {
                if rows.is_empty() {
                    return 0.0;
                }
                let k = rows.partition_point(|q| q.x < x).min(rows.len() - 1);
                if k == 0 {
                    return rows[0].final_stress;
                }
                let (a, b) = (rows[k - 1], rows[k]);
                let w = if b.x > a.x {
                    (x - a.x) / (b.x - a.x)
                } else {
                    0.0
                };
                a.final_stress + w * (b.final_stress - a.final_stress)
            };
            let (x0, x1) = (prof.x_start(), prof.x_end());
            let stress_stage = cs
                .stages
                .iter()
                .position(|s| s.tendons_on.contains(&p.name));
            for &(mi, xs, l) in &geo {
                for (j_end, x) in [(false, xs), (true, xs + l)] {
                    if x < x0 - 1e-9 || x > x1 + 1e-9 {
                        continue;
                    }
                    let dx = 1e-3 * (x1 - x0).max(1e-3);
                    let (xa, xb) = ((x - dx).max(x0), (x + dx).min(x1));
                    let slope = (prof.eval(xb).y - prof.eval(xa).y) / (xb - xa);
                    tendons_at.entry((mi, j_end)).or_default().push(TendonAt {
                        ap: prop.area * 1e6,
                        e: prof.eval(x).y * 1e3,
                        slope,
                        sigma_pe: sig_at(x) / 1e6,
                        fpk: prop.fpk,
                        ep: prop.ep,
                        duct_d: prop.duct_d * 1e3,
                        stage: stress_stage,
                    });
                }
            }
        }
    }

    // §7.1.5 option 1: CS Load-source state at the end of each stressing
    // stage (effects acting at tensioning).
    let mut at_tension: HashMap<usize, FrameAnalysisResult3D> = HashMap::new();
    if data.tendon_sigma_p == 1
        && let Some(st) = stages
    {
        for t in tendons_at.values().flatten() {
            if let Some(k) = t.stage
                && !at_tension.contains_key(&k)
                && let Some(e) = st.result.stage_ends.iter().find(|e| e.stage == k)
            {
                at_tension.insert(k, st.result.to_result(&e.by_source[0]));
            }
        }
    }
    let n_design = data.members.len().max(1);
    for (k_design, &eid) in data.members.iter().enumerate() {
        // Cancel checkpoint per design element (polish round, item 7).
        crate::progress::step(0.1 + 0.85 * k_design as f32 / n_design as f32, "PSC design")?;
        let Some(mi) = model.member_index(MemberId(eid)) else {
            res.warnings.push(trf!(
                "design element {eid} does not exist",
                "设计单元 {eid} 不存在"
            ));
            continue;
        };
        let m = &model.members()[mi];
        let Some(sid) = data.section_of(m) else {
            res.warnings.push(trf!(
                "element {eid}: no section assigned (Properties → Section or a design section)",
                "单元 {eid}：未指定截面（特性 → 截面 或设计截面）"
            ));
            continue;
        };
        let Some(sp) = model.section_prop(SectionId(sid)) else {
            res.warnings.push(trf!(
                "element {eid}: section {sid} not found",
                "单元 {eid}：未找到截面 {sid}"
            ));
            continue;
        };
        let dm = data.material_for(model, m.material.map(|x| x.0));
        if m.material.is_none() {
            res.warnings.push(trf!(
                "element {eid}: no material — C50 design values assumed",
                "单元 {eid}：无材料 — 按 C50 设计值考虑"
            ));
        }
        let rb = data
            .rebar_for(sid)
            .cloned()
            .unwrap_or_else(|| SectionRebar {
                section: sid,
                ..Default::default()
            });
        for j_end in [false, true] {
            let part = if j_end { "J" } else { "I" };
            let Some(ds) = design_section(&sp.shape, j_end) else {
                res.warnings.push(trf!(
                    "element {eid}: section '{}' has no geometry (Value section) — not designed",
                    "单元 {eid}：截面 '{}' 无几何形状（数值型截面）— 不进行设计",
                    sp.name
                ));
                break;
            };
            let g = ds.gross();
            let tendons = tendons_at.get(&(mi, j_end)).cloned().unwrap_or_default();
            let tp = tendon_cs
                .and_then(|t| end_forces(t, mi, j_end, axis))
                .unwrap_or((0.0, 0.0, 0.0));
            let np: f64 = tendons.iter().map(|t| t.sigma_pe * t.ap).sum();
            let m_prim: f64 = tendons.iter().map(|t| t.sigma_pe * t.ap * t.e).sum();
            let v_prim: f64 = tendons.iter().map(|t| t.sigma_pe * t.ap * t.slope).sum();
            let (mp2, vp2) = if tendon_cs.is_some() {
                (tp.1 - m_prim, tp.2 - v_prim)
            } else {
                (0.0, 0.0)
            };
            // Prestress stress field: Tendon (CS) or, without it, primary.
            let (pnc, pm) = if tendon_cs.is_some() {
                (tp.0, tp.1)
            } else {
                (np, m_prim)
            };
            // §6.1.5 section basis: gp = internal prestress, ga = service
            // actions, gc = construction-stage actions (before grouting).
            let (gp, ga, gc) = stage_bases(
                data.section_basis,
                &ds,
                &g,
                &tendons,
                &rb,
                &dm,
                eid,
                &mut res.warnings,
            );
            let sigma_p = |y: f64| sst::fibre_on(&gp, &g, pnc, pm, y);
            let fa = |nc: f64, m: f64, y: f64| sst::fibre_on(&ga, &g, nc, m, y);
            let fc = |nc: f64, m: f64, y: f64| sst::fibre_on(&gc, &g, nc, m, y);
            let sets = |ids: &[u32], warn: &mut Vec<String>| {
                combo_sets(model, an, ids, tendon_cs, mi, j_end, axis, warn)
            };
            let mut warn = Vec::new();
            let uls = sets(&data.uls, &mut warn);
            let freq = sets(&data.frequent, &mut warn);
            let quasi = sets(&data.quasi, &mut warn);
            let chr = sets(&data.characteristic, &mut warn);
            for w in warn {
                if !res.warnings.contains(&w) {
                    res.warnings.push(w);
                }
            }
            let row =
                |check, tag: &str, load: &str, demand, capacity, unit, detail: String| PscRow {
                    member: eid,
                    part,
                    check,
                    tag: tag.into(),
                    load: load.into(),
                    demand,
                    capacity,
                    unit,
                    extra_ng: None,
                    detail,
                };
            let mut cand: Vec<PscRow> = Vec::new();
            let fcu = dm.fcu_k;

            // ── ULS flexure + shear + torsion + eccentric. ───────────
            let mut shear_vu: HashMap<String, f64> = HashMap::new();
            let mut nm_curves: HashMap<bool, Vec<pd::NmPoint>> = HashMap::new();
            let mut nm_demands: HashMap<bool, Vec<(f64, f64)>> = HashMap::new();
            for f in &uls {
                let md = c.gamma0 * (f.m + c.gamma_p2 * mp2);
                let sag = md >= 0.0;
                let st = steel_for(&g, &rb, &dm, &tendons, &sigma_p, sag);
                let sec = if sag { ds.clone() } else { ds.flipped() };
                let fr = pd::flexural_capacity(&sec, &st, dm.fcd, fcu);
                if data.checks.flexure {
                    let mut r = row(
                        PscCheck::Flexure,
                        if sag { "+M" } else { "-M" },
                        &f.label,
                        md.abs() / 1e6,
                        fr.mu / 1e6,
                        "kN·m",
                        format!(
                            "x = {:.1} mm, ξb·h0 = {:.1} mm, h0 = {:.1} mm{}{}; Mp2 = {:.1} kN·m",
                            fr.x,
                            fr.xi_b * fr.h0,
                            fr.h0,
                            if fr.web_in_compression {
                                ", block in web (5.2.3-2)"
                            } else {
                                ""
                            },
                            if fr.small_x { ", x < 2a' (5.2.4)" } else { "" },
                            mp2 / 1e6
                        ),
                    );
                    if !fr.x_ok {
                        r.extra_ng = Some("x > ξb·h0 (over-reinforced, 5.2.2-3)".into());
                    }
                    if st.as_t + st.ap_t <= 0.0 {
                        r.extra_ng = Some("no tension steel".into());
                    }
                    cand.push(r);
                }
                if data.checks.shear && !shear_skip.contains(&(mi, j_end)) {
                    let pos_note: String = positions
                        .iter()
                        .filter(|p| p.member == eid && p.j_end == j_end)
                        .map(|p| {
                            format!(
                                "; §5.2.8 {} (target {:.3} m, at {:.3} m)",
                                p.kind, p.target, p.station
                            )
                        })
                        .collect();
                    let vd = c.gamma0 * (f.v + c.gamma_p2 * vp2);
                    let alpha1 = if sag {
                        c.alpha1_simple
                    } else {
                        c.alpha1_continuous
                    };
                    let same_dir = m_prim != 0.0 && m_prim.signum() == f.m.signum();
                    let alpha2 = match class {
                        MemberClass::Full | MemberClass::TypeA if !same_dir => c.alpha2_psc,
                        _ => 1.0,
                    };
                    let w_max = ds
                        .width_at(g.y_top - 1e-3 * g.h())
                        .max(ds.width_at(g.y_bot + 1e-3 * g.h()));
                    let alpha3 = if g.b_centroid >= 0.98 * w_max {
                        1.0
                    } else {
                        c.alpha3_flanged
                    };
                    let apb_sin: f64 = tendons
                        .iter()
                        .filter(|t| t.slope * vd < 0.0)
                        .map(|t| t.ap * (t.slope.abs() / (1.0 + t.slope * t.slope).sqrt()))
                        .sum();
                    let si = pd::ShearInput {
                        b: g.b_centroid,
                        h0: fr.h0,
                        fcu_k: fcu,
                        ftd: dm.ftd,
                        alpha1,
                        alpha2,
                        alpha3,
                        a_long: st.as_t + st.ap_t,
                        asv: rb.asv,
                        sv: rb.sv,
                        fsv: dm.stirrup_grade().fsv(),
                        apv: rb.apv,
                        sp: rb.sp,
                        fpv: dm.fpd,
                        apb_sin,
                        fpd: dm.fpd,
                        asb_sin: rb.asb_sin,
                        fsd: dm.rebar_grade().fsd(),
                        slab: data.slab,
                    };
                    let sr = pd::shear_capacity(&si, &c);
                    shear_vu.insert(f.label.clone(), sr.vu);
                    let tag = if vd >= 0.0 { "+V" } else { "-V" };
                    let note = if vd.abs() <= sr.v_lower {
                        ", ≤ 5.2.12 limit: detailing stirrups only"
                    } else {
                        ""
                    };
                    cand.push(row(
                        PscCheck::Shear,
                        tag,
                        &f.label,
                        vd.abs() / 1e3,
                        sr.vu / 1e3,
                        "kN",
                        format!(
                            "Vcs = {:.1}, Vsb = {:.1}, Vpb = {:.1} kN; α1 {:.2} α2 {:.2} α3 {:.2}; b = {:.0}, h0 = {:.0} mm, P = {:.2}, ρsv = {:.4}{note}{pos_note}",
                            sr.vcs / 1e3,
                            sr.vsb / 1e3,
                            sr.vpb / 1e3,
                            alpha1,
                            alpha2,
                            alpha3,
                            g.b_centroid,
                            fr.h0,
                            sr.p,
                            sr.rho_sv
                        ),
                    ));
                    cand.push(row(
                        PscCheck::ShearSection,
                        tag,
                        &f.label,
                        vd.abs() / 1e3,
                        sr.v_upper / 1e3,
                        "kN",
                        format!(
                            "0.51e-3·√fcu,k·b·h0, b = {:.0}, h0 = {:.0} mm",
                            g.b_centroid, fr.h0
                        ),
                    ));
                }
                // ── Torsion + shear–torsion (§5.5 style, partial). ────
                let td = c.gamma0 * f.t;
                if data.checks.torsion && td.abs() > 1.0e6 {
                    let vd = c.gamma0 * (f.v + c.gamma_p2 * vp2);
                    let inset = 0.5 * (rb.top_a + rb.bottom_a);
                    let tp_geo = pd::torsion_props(&ds, inset);
                    let ast1 = if rb.ast1 > 0.0 { rb.ast1 } else { rb.asv / 2.0 };
                    let astl = if rb.astl > 0.0 {
                        rb.astl
                    } else {
                        rb.top_as + rb.bottom_as
                    };
                    let beta_t = pd::shear_torsion_beta(vd, td, tp_geo.wt, g.b_centroid, fr.h0, &c);
                    let tr = pd::torsion_capacity(
                        &tp_geo,
                        &pd::TorsionInput {
                            ftd: dm.ftd,
                            fcu_k: fcu,
                            ast1,
                            sv: rb.sv,
                            fsv: dm.stirrup_grade().fsv(),
                            astl,
                            fsd: dm.rebar_grade().fsd(),
                            sigma_pc: if g.area > 0.0 { np / g.area } else { 0.0 },
                            beta_t,
                        },
                        &c,
                    );
                    let tag = if td >= 0.0 { "+T" } else { "-T" };
                    cand.push(row(
                        PscCheck::Torsion,
                        tag,
                        &f.label,
                        td.abs() / 1e6,
                        tr.tu / 1e6,
                        "kN·m",
                        format!(
                            "Wt = {:.3e} mm³, Acor = {:.3e} mm², ζ = {:.2}, βt = {:.3}; Tu,conc = {:.1}, Tu,steel = {:.1}, Tu,prestress = {:.1} kN·m; {} section (partial coefficients)",
                            tp_geo.wt,
                            tp_geo.acor,
                            tr.zeta,
                            beta_t,
                            tr.tu_conc / 1e6,
                            tr.tu_steel / 1e6,
                            tr.tu_prestress / 1e6,
                            if tp_geo.box_like { "box" } else { "solid (bounding rectangle)" }
                        ),
                    ));
                    let stress = ((vd / (g.b_centroid * fr.h0)).powi(2)
                        + (td / tp_geo.wt.max(1.0)).powi(2))
                    .sqrt();
                    cand.push(row(
                        PscCheck::TorsionSection,
                        tag,
                        &f.label,
                        stress,
                        tr.section_limit,
                        "MPa",
                        format!(
                            "√((V/bh0)²+(T/Wt)²) ≤ {:.3}·√fcu,k (partial)",
                            c.torsion_section
                        ),
                    ));
                    if let Some(&vu) = shear_vu.get(&f.label)
                        && vu > 0.0
                        && tr.tu > 0.0
                        && vd.abs() > 1.0
                    {
                        cand.push(row(
                            PscCheck::ShearTorsion,
                            tag,
                            &f.label,
                            vd.abs() / vu + td.abs() / tr.tu,
                            1.0,
                            "-",
                            format!(
                                "V/Vu + T/Tu = {:.3} + {:.3} (linear interaction, partial)",
                                vd.abs() / vu,
                                td.abs() / tr.tu
                            ),
                        ));
                    }
                    cand.push(row(
                        PscCheck::TorsionMinStirrup,
                        tag,
                        &f.label,
                        tr.rho_sv_min * 100.0,
                        tr.rho_sv * 100.0,
                        "%",
                        format!(
                            "ρsv,min = {:.3}·ftd/fsv required, ρsv provided (Ast1 = {ast1:.0} mm²{})",
                            c.torsion_stirrup_min,
                            if rb.ast1 > 0.0 { "" } else { " = Asv/2" }
                        ),
                    ));
                    let rho_tl_min = pd::torsion_long_min(
                        vd,
                        td,
                        g.b_centroid,
                        dm.ftd,
                        dm.rebar_grade().fsd(),
                        &c,
                    );
                    cand.push(row(
                        PscCheck::TorsionMinLong,
                        tag,
                        &f.label,
                        rho_tl_min * 100.0,
                        tr.rho_tl * 100.0,
                        "%",
                        format!(
                            "ρtl,min required, ρtl provided (Astl = {astl:.0} mm²{})",
                            if rb.astl > 0.0 {
                                ""
                            } else {
                                " = top+bottom As"
                            }
                        ),
                    ));
                }

                // ── Eccentric compression / tension (§5.3, partial). ──
                let ncd = c.gamma0 * f.nc;
                if data.checks.eccentric && ncd.abs() > c.axial_threshold * dm.fcd * g.area {
                    let sec_o = if sag { ds.clone() } else { ds.flipped() };
                    let alpha_ep = dm.ep / dm.ec;
                    let mut layers = vec![
                        pd::SteelLayer {
                            area: st.as_c,
                            depth: st.a_s_c,
                            f_tension: dm.rebar_grade().fsd(),
                            f_compression: dm.rebar_grade().fsd_c(),
                            e_mod: dm.rebar_grade().es(),
                            prestress: 0.0,
                        },
                        pd::SteelLayer {
                            area: st.as_t,
                            depth: g.h() - st.a_s,
                            f_tension: dm.rebar_grade().fsd(),
                            f_compression: dm.rebar_grade().fsd_c(),
                            e_mod: dm.rebar_grade().es(),
                            prestress: 0.0,
                        },
                    ];
                    for t in &tendons {
                        let y = g.yc + t.e;
                        layers.push(pd::SteelLayer {
                            area: t.ap,
                            depth: if sag { g.y_top - y } else { y - g.y_bot },
                            f_tension: dm.fpd,
                            f_compression: dm.fpd_c,
                            e_mod: dm.ep,
                            prestress: t.sigma_pe + alpha_ep * sigma_p(y),
                        });
                    }
                    let curve = nm_curves.entry(sag).or_insert_with(|| {
                        pd::interaction_curve(
                            &sec_o,
                            &pd::NmInput {
                                fcd: dm.fcd,
                                fcu_k: fcu,
                                layers: layers.clone(),
                            },
                            41,
                        )
                    });
                    let l0 = data.eff_length_factor
                        * model.member_length(MemberId(eid)).unwrap_or(0.0)
                        * 1e3;
                    let e0 = if ncd.abs() > 1.0 {
                        md.abs() / ncd.abs()
                    } else {
                        0.0
                    };
                    let eta = pd::magnification_eta(l0, g.h(), fr.h0, e0, ncd, dm.fcd, g.area, &c);
                    let md_eta = eta * md.abs();
                    nm_demands
                        .entry(sag)
                        .or_default()
                        .push((ncd / 1e3, eta * md / 1e6));
                    let nc_max = curve.last().map_or(0.0, |p| p.nc);
                    let nc_min = curve.first().map_or(0.0, |p| p.nc);
                    let tag = if sag { "+M" } else { "-M" };
                    match pd::moment_capacity_at(curve, ncd) {
                        Some(m_cap) => {
                            let ecc = if e0 > 0.3 * fr.h0 {
                                "large eccentricity"
                            } else {
                                "small eccentricity"
                            };
                            cand.push(row(
                                if ncd >= 0.0 {
                                    PscCheck::EccentricCompression
                                } else {
                                    PscCheck::EccentricTension
                                },
                                tag,
                                &f.label,
                                md_eta / 1e6,
                                m_cap / 1e6,
                                "kN·m",
                                format!(
                                    "Nc = {:.0} kN, e0 = {:.0} mm ({ecc}), η = {:.3} (l0 = {:.0} mm), N-M curve {}…{} kN (partial)",
                                    ncd / 1e3,
                                    e0,
                                    eta,
                                    l0,
                                    (nc_min / 1e3).round(),
                                    (nc_max / 1e3).round()
                                ),
                            ));
                            // Biaxial simplified check (partial).
                            let mo = c.gamma0 * f.m_other;
                            if mo.abs() > 0.05 * md.abs().max(1.0) && m_cap > 0.0 {
                                let tp_geo = pd::torsion_props(&ds, 0.0);
                                let w_other = tp_geo.b.max(1.0);
                                let sec_other = pd::DesignSection::rectangle(g.h(), w_other);
                                let a_t = if st.as_t + st.ap_t > 0.0 {
                                    (st.as_t * st.a_s + st.ap_t * st.a_p) / (st.as_t + st.ap_t)
                                } else {
                                    st.a_s
                                };
                                let layers_other = vec![
                                    pd::SteelLayer {
                                        area: st.as_c + st.ap_c,
                                        depth: st.a_s_c,
                                        f_tension: dm.rebar_grade().fsd(),
                                        f_compression: dm.rebar_grade().fsd_c(),
                                        e_mod: dm.rebar_grade().es(),
                                        prestress: 0.0,
                                    },
                                    pd::SteelLayer {
                                        area: st.as_t + st.ap_t,
                                        depth: w_other - a_t,
                                        f_tension: dm.rebar_grade().fsd(),
                                        f_compression: dm.rebar_grade().fsd_c(),
                                        e_mod: dm.rebar_grade().es(),
                                        prestress: 0.0,
                                    },
                                ];
                                let curve_other = pd::interaction_curve(
                                    &sec_other,
                                    &pd::NmInput {
                                        fcd: dm.fcd,
                                        fcu_k: fcu,
                                        layers: layers_other,
                                    },
                                    25,
                                );
                                if let Some(mo_cap) = pd::moment_capacity_at(&curve_other, ncd)
                                    && mo_cap > 0.0
                                {
                                    let a = c.biaxial_alpha;
                                    cand.push(row(
                                        PscCheck::BiaxialEccentric,
                                        tag,
                                        &f.label,
                                        (md_eta / m_cap).powf(a)
                                            + (mo.abs() / mo_cap).powf(a),
                                        1.0,
                                        "-",
                                        format!(
                                            "(M/Mu)^α+(M'/Mu')^α, α = {a:.2}, M' = {:.0} kN·m, Mu' = {:.0} kN·m (equivalent rectangle, partial)",
                                            mo.abs() / 1e6,
                                            mo_cap / 1e6
                                        ),
                                    ));
                                }
                            }
                        }
                        None => {
                            let mut r = row(
                                if ncd >= 0.0 {
                                    PscCheck::EccentricCompression
                                } else {
                                    PscCheck::EccentricTension
                                },
                                tag,
                                &f.label,
                                md_eta / 1e6,
                                0.0,
                                "kN·m",
                                format!(
                                    "Nc = {:.0} kN outside N-M curve {}…{} kN",
                                    ncd / 1e3,
                                    (nc_min / 1e3).round(),
                                    (nc_max / 1e3).round()
                                ),
                            );
                            r.extra_ng = Some("axial force beyond section capacity".into());
                            cand.push(r);
                        }
                    }
                    if ncd > 0.0 {
                        let b_min = pd::torsion_props(&ds, 0.0).b.min(g.h()).max(1.0);
                        let lambda = l0 / b_min;
                        let phi = pd::stability_phi(lambda, &c);
                        cand.push(row(
                            PscCheck::AxialStability,
                            tag,
                            &f.label,
                            ncd / 1e3,
                            phi * nc_max / 1e3,
                            "kN",
                            format!(
                                "φ = {phi:.3} (λ = l0/b = {lambda:.1}, l0 = {l0:.0} mm), Nc,max = {:.0} kN (partial φ fit)",
                                nc_max / 1e3
                            ),
                        ));
                    } else {
                        cand.push(row(
                            PscCheck::AxialTension,
                            tag,
                            &f.label,
                            ncd.abs() / 1e3,
                            nc_min.abs() / 1e3,
                            "kN",
                            "axial tension capacity from N-M curve end point (partial)".into(),
                        ));
                    }
                }
            }
            for (sag, curve) in &nm_curves {
                res.interaction.push(InteractionCurve {
                    member: eid,
                    part,
                    sagging: *sag,
                    points: curve.iter().map(|p| (p.nc / 1e3, p.m / 1e6)).collect(),
                    demands: nm_demands.get(sag).cloned().unwrap_or_default(),
                });
            }

            // ── §6.3 crack resistance. ───────────────────────────────
            let edges = [("top", g.y_top), ("bottom", g.y_bot)];
            if data.checks.crack && class != MemberClass::Rc {
                for f in &freq {
                    for (tag, y) in edges {
                        let sst = -fa(f.nc, f.m, y);
                        let spc = sigma_p(y);
                        if class == MemberClass::TypeB {
                            continue;
                        }
                        let (fr, _) =
                            pd::normal_crack(class, data.precast, sst, 0.0, spc, dm.ftk, &c);
                        if let Some(k) = fr {
                            cand.push(row(
                                PscCheck::CrackNormal,
                                tag,
                                &f.label,
                                k.demand,
                                k.capacity,
                                "MPa",
                                format!("σst = {sst:.3}, σpc = {spc:.3} MPa"),
                            ));
                        }
                    }
                }
                if class == MemberClass::TypeA {
                    for f in &quasi {
                        for (tag, y) in edges {
                            let slt = -fa(f.nc, f.m, y);
                            let spc = sigma_p(y);
                            cand.push(row(
                                PscCheck::CrackNormalLong,
                                tag,
                                &f.label,
                                slt,
                                spc,
                                "MPa",
                                format!("σlt = {slt:.3}, σpc = {spc:.3} MPa"),
                            ));
                        }
                    }
                }
                if class == MemberClass::TypeB {
                    match dead_cs.and_then(|d| end_forces(d, mi, j_end, axis)) {
                        Some((nc, mm, _)) => {
                            for (tag, y) in edges {
                                let s = -fa(nc, mm, y);
                                let spc = sigma_p(y);
                                cand.push(row(
                                    PscCheck::Decompression,
                                    tag,
                                    "Dead Load (CS)",
                                    s,
                                    spc,
                                    "MPa",
                                    format!("σ(self weight) = {s:.3}, σpc = {spc:.3} MPa"),
                                ));
                            }
                        }
                        None => res.warnings.push(
                            "Type B decompression check needs the Dead Load (CS) case".into(),
                        ),
                    }
                }
            }
            // Principal stresses at 11 levels.
            let levels: Vec<f64> = std::iter::once(g.yc)
                .chain((1..10).map(|k| g.y_bot + g.h() * k as f64 / 10.0))
                .collect();
            let sigma_cy = |b: f64| {
                if rb.sp > 0.0 && b > 0.0 {
                    0.6 * rb.sigma_pv * rb.apv / (b * rb.sp)
                } else {
                    0.0
                }
            };
            let principal_max = |f: &ForceSet| -> (f64, f64, f64, f64) {
                let (mut tp_max, mut cp_max, mut y_tp, mut y_cp) =
                    (f64::NEG_INFINITY, f64::NEG_INFINITY, g.yc, g.yc);
                let v = f.v + tp.2;
                for &y in &levels {
                    let b = ds.width_at(y);
                    if b <= 1e-6 {
                        continue;
                    }
                    let sx = fa(f.nc, f.m, y) + sigma_p(y);
                    let tau = v * ds.static_moment_above(y, ga.yc) / (b * ga.inertia);
                    let (t, cc) = pd::principal(sx, sigma_cy(b), tau);
                    if t > tp_max {
                        tp_max = t;
                        y_tp = y;
                    }
                    if cc > cp_max {
                        cp_max = cc;
                        y_cp = y;
                    }
                }
                (tp_max, y_tp - g.y_bot, cp_max, y_cp - g.y_bot)
            };
            if data.checks.principal && class != MemberClass::Rc {
                let lim = pd::tp_limit(class, data.precast, dm.ftk, &c);
                for f in &freq {
                    let (t, y, _, _) = principal_max(f);
                    cand.push(row(
                        PscCheck::PrincipalTension,
                        "",
                        &f.label,
                        t,
                        lim,
                        "MPa",
                        format!(
                            "at {y:.0} mm above the bottom; stirrups: {}",
                            if t <= c.stirrup_tp_ftk * dm.ftk {
                                "detailing only (7.1.6)"
                            } else {
                                "sv = fsk·Asv/(σtp·b) (7.1.6)"
                            }
                        ),
                    ));
                }
            }
            // ── §7.1.5 / 7.1.6 service stresses (characteristic). ─────
            if data.checks.stress {
                for f in &chr {
                    for (tag, y) in edges {
                        let s = fa(f.nc, f.m, y) + sigma_p(y);
                        cand.push(row(
                            PscCheck::Compression,
                            tag,
                            &f.label,
                            s,
                            c.conc_service * dm.fck,
                            "MPa",
                            format!("σkc + σpt = {s:.3} MPa"),
                        ));
                    }
                    if class != MemberClass::Rc {
                        let (_, _, cp, y) = principal_max(f);
                        cand.push(row(
                            PscCheck::PrincipalCompression,
                            "",
                            &f.label,
                            cp,
                            c.principal_comp * dm.fck,
                            "MPa",
                            format!("at {y:.0} mm above the bottom"),
                        ));
                    }
                    for t in &tendons {
                        let y = g.yc + t.e;
                        // P10b option: σkt of the loads applied after
                        // stressing only (post-tensioned).
                        let (excl, opt) = match (
                            data.tendon_sigma_p,
                            t.stage.and_then(|k| at_tension.get(&k)),
                        ) {
                            (1, Some(r)) => {
                                let (nc0, m0, _) =
                                    end_forces(r, mi, j_end, axis).unwrap_or((0.0, 0.0, 0.0));
                                (fc(nc0, m0, y), "σkt excl. effects at tensioning (partial)")
                            }
                            (1, None) => (0.0, "σkt literal (no stressing-stage result)"),
                            _ => (0.0, "σkt literal (7.1.5)"),
                        };
                        let sp_ = sigma_p_715(t.ep / dm.ec, fa(f.nc, f.m, y), excl);
                        let k = match dm.tendon_steel() {
                            TendonSteel::ThreadedBar => c.tendon_bar_service,
                            _ if data.external => c.tendon_external_service,
                            _ => c.tendon_strand_service,
                        };
                        cand.push(row(
                            PscCheck::TendonStress,
                            "",
                            &f.label,
                            t.sigma_pe + sp_,
                            k * t.fpk,
                            "MPa",
                            format!(
                                "σpe = {:.1}, σp = αEp·σkt = {:.2} MPa (e = {:.0} mm); {opt}",
                                t.sigma_pe, sp_, t.e
                            ),
                        ));
                    }
                }
            }
            // ── §6.4 crack width (RC / Type B). ──────────────────────
            if data.checks.crack_width && matches!(class, MemberClass::Rc | MemberClass::TypeB) {
                let (lim_rc, lim_b) = pd::crack_limit(data.env);
                let lim =
                    if class == MemberClass::Rc || dm.tendon_steel() == TendonSteel::ThreadedBar {
                        lim_rc
                    } else {
                        lim_b.unwrap_or(0.0)
                    };
                for f in &freq {
                    let ms = if class == MemberClass::TypeB {
                        f.m + mp2
                    } else {
                        f.m
                    };
                    let sag = ms >= 0.0;
                    let st = steel_for(&g, &rb, &dm, &tendons, &sigma_p, sag);
                    let (d, cover) = if sag {
                        (rb.bottom_d, rb.bottom_c)
                    } else {
                        (rb.top_d, rb.top_c)
                    };
                    let ft = st.as_t + st.ap_t;
                    if ft <= 0.0 {
                        continue;
                    }
                    let a = (st.as_t * st.a_s + st.ap_t * st.a_p) / ft;
                    let h0 = g.h() - a;
                    let edge_y = if sag {
                        g.y_bot + 1e-3 * g.h()
                    } else {
                        g.y_top - 1e-3 * g.h()
                    };
                    let b_edge = ds.width_at(edge_y);
                    let ml = quasi
                        .iter()
                        .map(|q| {
                            if class == MemberClass::TypeB {
                                q.m + mp2
                            } else {
                                q.m
                            }
                        })
                        .filter(|q| q.signum() == ms.signum())
                        .map(f64::abs)
                        .fold(0.0, f64::max);
                    let sigma_ss = if class == MemberClass::Rc {
                        if st.as_t <= 0.0 {
                            continue;
                        }
                        pd::sigma_ss_rc(ms.abs(), st.as_t, h0, &c)
                    } else {
                        let alpha = dm.ep / dm.ec;
                        let np0: f64 = tendons
                            .iter()
                            .map(|t| t.ap * (t.sigma_pe + alpha * sigma_p(g.yc + t.e)))
                            .sum();
                        // Np0 position (from the tension edge) vs tension steel centroid.
                        let y_np = if np0 > 0.0 {
                            tendons
                                .iter()
                                .map(|t| {
                                    t.ap * (t.sigma_pe + alpha * sigma_p(g.yc + t.e)) * (g.yc + t.e)
                                })
                                .sum::<f64>()
                                / np0
                        } else {
                            g.yc
                        };
                        let from_edge = if sag { y_np - g.y_bot } else { g.y_top - y_np };
                        let ep = from_edge - a;
                        // γ'f of the compression flange.
                        let (cy, sgn) = if sag { (g.y_top, -1.0) } else { (g.y_bot, 1.0) };
                        let bf = ds.width_at(cy + sgn * 1e-3 * g.h());
                        let mut hf = 0.0;
                        for k in 1..=400 {
                            let yy = cy + sgn * g.h() * k as f64 / 400.0;
                            if ds.width_at(yy) < 0.5 * (bf + g.b_centroid) {
                                hf = g.h() * k as f64 / 400.0;
                                break;
                            }
                        }
                        let hf = hf.min(0.2 * h0);
                        let gf = ((bf - g.b_centroid) * hf / (g.b_centroid * h0)).max(0.0);
                        pd::sigma_ss_type_b(ms.abs(), np0, ep, ft, h0, gf)
                    };
                    let es = if st.as_t > 0.0 { st.rebar.es() } else { dm.ep };
                    let rho_te = ft / (2.0 * a * b_edge.max(1.0));
                    let w = pd::crack_width(
                        &pd::CrackInput {
                            c1: if dm.rebar_grade() == RebarGrade::Hpb300 {
                                c.c1_plain
                            } else {
                                c.c1_deformed
                            },
                            c3: if data.slab && class == MemberClass::Rc {
                                c.c3_slab
                            } else {
                                c.c3_flexure
                            },
                            ml_over_ms: if ms.abs() > 0.0 { ml / ms.abs() } else { 0.0 },
                            sigma_ss,
                            es,
                            cover,
                            d,
                            rho_te,
                        },
                        &c,
                    );
                    cand.push(row(PscCheck::CrackWidth, if sag { "bottom" } else { "top" }, &f.label, w, lim, "mm", format!("{}σss = {sigma_ss:.1} MPa, ρte = {rho_te:.4}, Ml/Ms = {:.2}, c = {cover:.0}, d = {d:.0} mm", if sigma_ss <= 0.0 { "steel in compression (no crack), " } else { "" }, if ms.abs() > 0.0 { ml / ms.abs() } else { 0.0 })));
                }
            }
            keep_max(&mut res.rows, cand);

            // ── §7.2.8 construction stresses. ────────────────────────
            if data.checks.construction
                && let Some(st) = stages
            {
                let td = if data.strength_by_age {
                    model.construction().member_td(model, m).map(|t| t.0)
                } else {
                    None
                };
                let mut cand = Vec::new();
                for (k, step) in st.result.steps.iter().enumerate() {
                    let last = st
                        .result
                        .steps
                        .get(k + 1)
                        .is_none_or(|n| n.stage != step.stage);
                    if step.step != 0 && !last {
                        continue;
                    }
                    if !st
                        .active
                        .get(step.stage)
                        .and_then(|a| a.get(mi))
                        .copied()
                        .unwrap_or(false)
                    {
                        continue;
                    }
                    let r = st.result.to_result(&step.total);
                    let Some((nc, mm, _)) = end_forces(&r, mi, j_end, axis) else {
                        continue;
                    };
                    let label = st.step_label(k).unwrap_or_default();
                    let (fcu_c, how) = match (&td, st.concrete_age(mi, step.time)) {
                        (Some(td), Some(age)) => {
                            let b = td.mc90().beta_cc(age).min(data.strength_age_cap);
                            (b * fcu, format!("age {age:.1} d, βcc = {b:.3}"))
                        }
                        _ => (
                            data.construction_strength * fcu,
                            format!("fixed {:.2}·fcu,k", data.construction_strength),
                        ),
                    };
                    let (fck_c, ftk_c) = ConcreteDesign::construction(fcu_c);
                    for (tag, y) in edges {
                        let s = fc(nc, mm, y);
                        let rho = if tag == "top" {
                            rb.top_as
                        } else {
                            rb.bottom_as
                        } / g.area;
                        let kc = if class == MemberClass::Rc {
                            c.cs_comp_rc
                        } else {
                            c.cs_comp
                        };
                        cand.push(row(
                            PscCheck::ConstructionCompression,
                            tag,
                            &label,
                            s,
                            kc * fck_c,
                            "MPa",
                            format!("f'cu = {fcu_c:.1} ({how}), f'ck = {fck_c:.2} MPa"),
                        ));
                        if class != MemberClass::Rc {
                            // §7.2.8 is a reinforcement requirement: demand =
                            // required ρ for σtct, capacity = provided ρ (%).
                            let sig = -s;
                            let req = pd::construction_tension_required_rho(sig, ftk_c, &c);
                            let req_rho = req.unwrap_or(c.cs_rho_high);
                            let need_as = req_rho * g.area;
                            let mut r = row(
                                PscCheck::ConstructionTension,
                                tag,
                                &label,
                                req_rho * 100.0,
                                rho * 100.0,
                                "%",
                                format!(
                                    "σtct = {sig:.3} MPa (0.70f'tk = {:.3}, 1.15f'tk = {:.3}; f'tk = {ftk_c:.2} MPa), ρ = A's/A = {:.3} % \
                                     provided, A's ≥ {need_as:.0} mm² required (A'p excluded, post-tensioned)",
                                    c.cs_tens_low * ftk_c,
                                    c.cs_tens_high * ftk_c,
                                    rho * 100.0
                                ),
                            );
                            if req.is_none() {
                                r.extra_ng = Some(trf!(
                                    "σtct = {sig:.3} MPa > 1.15f'tk = {:.3} MPa (not permitted)",
                                    "σtct = {sig:.3} MPa > 1.15f'tk = {:.3} MPa（不允许）",
                                    c.cs_tens_high * ftk_c
                                ));
                            }
                            cand.push(r);
                        }
                    }
                }
                keep_max(&mut res.rows, cand);
            }
        }
    }
    if data.checks.deflection {
        deflection(model, an, data, &c, tendon_cs, &mut res);
    }
    Ok(res)
}

/// §6.5 long-term deflection, camber and pre-camber per span of the
/// design element chain.
fn deflection(
    model: &EditModel,
    an: &AnalysisResult,
    data: &PscDesignData,
    c: &DesignCoefficients,
    tendon_cs: Option<&FrameAnalysisResult3D>,
    res: &mut PscResults,
) {
    if data.deflection.is_empty() {
        res.warnings.push("No deflection combination (frequent vehicle + pedestrian, no impact) assigned: §6.5 skipped".into());
        return;
    }
    let ids: Vec<MemberId> = data.members.iter().map(|&m| MemberId(m)).collect();
    let Ok(chain) = model.member_chain(&ids) else {
        res.warnings
            .push("Deflection check needs the design elements to form one chain".into());
        return;
    };
    let Ok(fm) = model.to_frame_model_for_case(
        model
            .load_cases()
            .first()
            .map_or(crate::edit_model::LoadCaseId(0), |c| c.id),
    ) else {
        return;
    };
    let idx: HashMap<u32, usize> = model
        .nodes()
        .iter()
        .enumerate()
        .map(|(i, n)| (n.id.0, i))
        .collect();
    // Chain nodes: (node index, chain x, axis vector, member index).
    let mut pts: Vec<(usize, f64, [f64; 3], usize)> = Vec::new();
    let mut x = 0.0;
    for (k, (mid, fwd)) in chain.iter().enumerate() {
        let Some(mi) = model.member_index(*mid) else {
            return;
        };
        let mm = &model.members()[mi];
        let (ni, nj) = if *fwd {
            (mm.node_i, mm.node_j)
        } else {
            (mm.node_j, mm.node_i)
        };
        let (Some(a), Some(b)) = (model.node(mm.node_i), model.node(mm.node_j)) else {
            return;
        };
        let Some(el) = fm.member(mi) else { return };
        let Ok((_, y, z)) = el.local_axes((a.x, a.y, a.z), (b.x, b.y, b.z)) else {
            return;
        };
        let ax = if data.axis == 2 { z } else { y };
        let l = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
        if k == 0 {
            pts.push((idx[&ni.0], 0.0, ax, mi));
        }
        x += l;
        pts.push((idx[&nj.0], x, ax, mi));
    }
    let supported: Vec<bool> = pts
        .iter()
        .map(|p| model.support(model.nodes()[p.0].id).is_some())
        .collect();
    let disp = |r: &FrameAnalysisResult3D, p: &(usize, f64, [f64; 3], usize)| -> f64 {
        let u = &r.displacements;
        (0..3)
            .map(|k| u.get(6 * p.0 + k).copied().unwrap_or(0.0) * p.2[k])
            .sum::<f64>()
    };
    // Deflection along the chain (relative to the support chord).
    let rel = |r: &FrameAnalysisResult3D, a: usize, b: usize| -> Vec<f64> {
        let (da, db) = (disp(r, &pts[a]), disp(r, &pts[b]));
        let (xa, xb) = (pts[a].1, pts[b].1);
        (a..=b)
            .map(|k| {
                let w = if xb > xa {
                    (pts[k].1 - xa) / (xb - xa)
                } else {
                    0.0
                };
                disp(r, &pts[k]) - (da + w * (db - da))
            })
            .collect()
    };
    // Spans: between supports; cantilevers at unsupported chain ends.
    let sup: Vec<usize> = (0..pts.len()).filter(|&k| supported[k]).collect();
    if sup.is_empty() {
        res.warnings
            .push("Deflection: no supports on the design chain".into());
        return;
    }
    let mut spans: Vec<(usize, usize, bool)> =
        sup.windows(2).map(|w| (w[0], w[1], false)).collect();
    if sup[0] > 0 {
        spans.insert(0, (0, sup[0], true));
    }
    if *sup.last().unwrap() < pts.len() - 1 {
        spans.push((*sup.last().unwrap(), pts.len() - 1, true));
    }
    let fcu = data
        .material_for(model, model.members()[pts[0].3].material.map(|m| m.0))
        .fcu_k;
    let eta = pd::eta_theta(fcu);
    let combos: Vec<&crate::app_state::ComboResult> = data
        .deflection
        .iter()
        .filter_map(|id| an.combinations.iter().find(|c| c.combination.0 == *id))
        .collect();
    let freq: Vec<&crate::app_state::ComboResult> = data
        .frequent
        .iter()
        .filter_map(|id| an.combinations.iter().find(|c| c.combination.0 == *id))
        .collect();
    let class = data.member_class();
    for (a, b, cant) in spans {
        let len = pts[b].1 - pts[a].1;
        if len <= 0.0 {
            continue;
        }
        // Cantilever chord: fixed end displacement / rotation is not
        // removed beyond the support value (partial).
        let rel_c = |r: &FrameAnalysisResult3D| -> Vec<f64> {
            if cant {
                let s = if a == 0 { b } else { a };
                let d0 = disp(r, &pts[s]);
                (a..=b).map(|k| disp(r, &pts[k]) - d0).collect()
            } else {
                rel(r, a, b)
            }
        };
        let mut worst = (0.0f64, String::new());
        for cr in &combos {
            for r in std::iter::once(&cr.result).chain(cr.min.as_ref()) {
                let d = rel_c(r)
                    .into_iter()
                    .fold(0.0f64, |m, v| if v.abs() > m.abs() { v } else { m });
                if d.abs() > worst.0.abs() {
                    worst = (d, cr.name.clone());
                }
            }
        }
        // Stiffness factor EcI/B (B0 = 0.95EcI0; Type B / RC cracked at the
        // largest frequent moment of the span — partial).
        let mut factor = 1.0 / c.b0_factor;
        if matches!(class, MemberClass::TypeB | MemberClass::Rc) {
            let mut ms_max = 0.0f64;
            let mut at = None;
            for k in a..b {
                let mi = pts[k + 1].3;
                for fr in &freq {
                    for j_end in [false, true] {
                        if let Some((_, m, _)) = end_forces(&fr.result, mi, j_end, data.axis)
                            && m.abs() > ms_max
                        {
                            ms_max = m.abs();
                            at = Some((mi, j_end, m >= 0.0));
                        }
                    }
                }
            }
            if let Some((mi, j_end, sag)) = at {
                let mm = &model.members()[mi];
                if let Some(sp) = data
                    .section_of(mm)
                    .and_then(|s| model.section_prop(SectionId(s)))
                    && let Some(ds) = design_section(&sp.shape, j_end)
                {
                    let ds = if sag { ds } else { ds.flipped() };
                    let g = ds.gross();
                    let dm = data.material_for(model, mm.material.map(|x| x.0));
                    let rb = data.rebar_for(sp.id.0).cloned().unwrap_or_default();
                    let (as_t, a_s) = if sag {
                        (rb.bottom_as, rb.bottom_a)
                    } else {
                        (rb.top_as, rb.top_a)
                    };
                    let n = dm.rebar_grade().es() / dm.ec;
                    if as_t > 0.0 {
                        let (_, icr) = pd::cracked_section(&ds, &[(as_t, g.h() - a_s, n)]);
                        let w0 = g.inertia / g.yb();
                        let gam = 2.0 * g.s0 / w0;
                        let sigma_pc = if class == MemberClass::TypeB {
                            tendon_cs
                                .and_then(|t| end_forces(t, mi, j_end, data.axis))
                                .map_or(0.0, |(nc, m, _)| {
                                    let m = if sag { m } else { -m };
                                    nc / g.area - m * g.yb() / g.inertia
                                })
                        } else {
                            0.0
                        };
                        let mcr = (sigma_pc + gam * dm.ftk) * w0;
                        let b0 = c.b0_factor * dm.ec * g.inertia;
                        let bcr = dm.ec * icr;
                        let bb = if class == MemberClass::Rc {
                            pd::stiffness_rc(b0, bcr, mcr, ms_max)
                        } else {
                            pd::stiffness_type_b(b0, bcr, mcr, ms_max)
                        };
                        factor = dm.ec * g.inertia / bb;
                    }
                }
            }
        }
        let long = eta * worst.0.abs() * factor * 1e3; // mm
        let limit = len * 1e3
            / if cant {
                c.cantilever_limit
            } else {
                c.span_limit
            };
        // Camber (§6.5.4) and pre-camber (§6.5.5).
        let camber = tendon_cs.map_or(0.0, |t| {
            rel_c(t)
                .into_iter()
                .fold(0.0f64, |m, v| if v > m { v } else { m })
        }) * c.camber_factor
            * 1e3;
        let long_freq = freq
            .first()
            .map_or(0.0, |f| {
                rel_c(&f.result)
                    .into_iter()
                    .fold(0.0f64, |m, v| if v.abs() > m.abs() { v } else { m })
            })
            .abs()
            * eta
            * factor
            * 1e3;
        let pre = if class == MemberClass::Rc {
            if long_freq <= len * 1e3 / c.rc_no_precamber {
                0.0
            } else {
                long_freq
            }
        } else {
            pd::precamber_psc(long_freq, camber)
        };
        let (na, nb) = (model.nodes()[pts[a].0].id.0, model.nodes()[pts[b].0].id.0);
        res.rows.push(PscRow {
            member: model.members()[pts[a + 1].3].id.0,
            part: "Span",
            check: PscCheck::Deflection,
            tag: format!("{na}-{nb}{}", if cant { " cantilever" } else { "" }),
            load: worst.1,
            demand: long,
            capacity: limit,
            unit: "mm",
            extra_ng: None,
            detail: format!(
                "L = {len:.2} m, FE δ = {:.2} mm, ηθ = {eta:.3}, EcI/B = {factor:.3}; camber 2.0·δp = {camber:.2} mm, long-term frequent δ = {long_freq:.2} mm, pre-camber = {pre:.2} mm{}",
                worst.0.abs() * 1e3,
                if pre > 0.0 { " (required)" } else { " (not required)" }
            ),
        });
    }
}

#[cfg(test)]
#[path = "psc_design_tests.rs"]
mod tests;
