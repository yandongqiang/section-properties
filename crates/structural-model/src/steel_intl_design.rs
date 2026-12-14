//! Civil NX *Design › Steel Design* to ANSI/AISC 360-22 (LRFD + ASD)
//! and EN 1993-1-1 (legacy-rewrite round 3, 2026-12; the legacy-main
//! implementation was reference only for scope).
//!
//! [`SteelIntlData`] (saved in `LoadsData::steel_intl`) holds the chosen
//! code and method, the editable coefficients of both codes, the design
//! combinations (strength / serviceability roles), per-material grade
//! overrides and per-member design parameters (K / unbraced lengths,
//! Cb / C1 / Cm overrides, EC3 buckling curves, class override, net
//! area, block-shear areas, exclusion).  [`run`] collects member forces
//! at i / mid / j from every strength combination (max and min sides),
//! runs the design-codes check of the selected code and keeps, per
//! member and check kind, the governing row.  Deflection uses the
//! serviceability combinations (chord-relative mid-point).
//!
//! Load combinations are the user's: LRFD and ASD use different
//! combination sets (ASCE 7), and EC3 combinations follow EN 1990 —
//! the GUI and report state this; nothing here generates or verifies
//! combinations.  Axis mapping: major (strong) axis = member-local y
//! bending (`My`, `Iy`), minor = `Mz` / `Iz`, web shear `V = Vz`.
//! Midspan moments are reconstructed from the end forces assuming
//! uniform transverse load (same assumption as the GB rounds).

use std::collections::HashMap;

use design_codes::aisc360::{self, Method as AiscMethod};
use design_codes::en1993::{self, BucklingCurve as Ec3Curve, SectionClass as Ec3Class};
use design_codes::gb50017::ShapeKind;
use design_codes::materials::MaterialType;
use design_codes::steel_member::{
    MemberCheck, MemberForces, MemberSection, plastic_moduli, torsion_estimate, warping_estimate,
};
use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::edit_model::{EditMember, EditModel};
use crate::properties::SectionShape;
use crate::steel_design::section_props;
use nx_i18n::trf;

// ── Coefficient mirrors (serde) ──────────────────────────────────────────

macro_rules! coeff_mirror {
    ($name:ident, $module:ident, [$($f:ident),* $(,)?]) => {
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct $name { $(pub $f: f64,)* }
        impl Default for $name {
            fn default() -> Self { Self::from($module::Coefficients::default()) }
        }
        impl From<$module::Coefficients> for $name {
            fn from(c: $module::Coefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl $name {
            pub fn to_crate(&self) -> $module::Coefficients {
                $module::Coefficients { $($f: self.$f,)* }
            }
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!(
    AiscCoeffMirror,
    aisc360,
    [
        e_mpa,
        phi_t_yield,
        phi_t_rupture,
        phi_c,
        phi_b,
        phi_v,
        phi_v_rolled,
        omega_t_yield,
        omega_t_rupture,
        omega_c,
        omega_b,
        omega_v,
        omega_v_rolled,
        kv,
        cb_cap,
        ltb_anchor,
        kl_r_limit_comp,
        l_r_limit_tens,
        defl_limit_den,
    ]
);

coeff_mirror!(
    Ec3CoeffMirror,
    en1993,
    [
        e_mpa,
        g_mpa,
        gamma_m0,
        gamma_m1,
        gamma_m2,
        eta_shear,
        alpha_a0,
        alpha_a,
        alpha_b,
        alpha_c,
        alpha_d,
        c1_default,
        lambda_lt_ignore,
        defl_limit_den,
    ]
);

// ── Input data ───────────────────────────────────────────────────────────

/// Design code selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntlCode {
    Aisc,
    Ec3,
}

impl IntlCode {
    pub fn label(self) -> &'static str {
        match self {
            IntlCode::Aisc => "ANSI/AISC 360-22",
            IntlCode::Ec3 => "EN 1993-1-1 (Eurocode 3)",
        }
    }
}

/// Per-material grade override.  `fy` / `fu` of 0 = code table value.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct IntlGradeOverride {
    pub material: u32,
    /// Grade name in the selected code (A36 / A572 Gr.50 / A992 or
    /// S235…S460); empty = from the material.
    pub grade: String,
    pub fy: f64,
    pub fu: f64,
}

impl Default for IntlGradeOverride {
    fn default() -> Self {
        Self {
            material: 0,
            grade: String::new(),
            fy: 0.0,
            fu: 0.0,
        }
    }
}

/// Per-member design parameters (only members that differ from the
/// defaults need an entry).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct IntlMemberParam {
    pub member: u32,
    /// Effective length factors (major / minor axis buckling).
    pub kx: f64,
    pub ky: f64,
    /// Explicit effective lengths (m); 0 = K × member length.
    pub l0x: f64,
    pub l0y: f64,
    /// Lateral unbraced length Lb (m); 0 = member length.
    pub lb: f64,
    /// Cb override (AISC F1); 0 = auto from the moment diagram.
    pub cb: f64,
    /// C1 override (EC3 Mcr); 0 = coefficient default.
    pub c1: f64,
    /// Cm override (EC3 Annex B); 0 = auto from end moments.
    pub cm: f64,
    /// EC3 buckling curves: −1 auto (Table 6.2), 0 a0 … 4 d.
    pub curve_major: i8,
    pub curve_minor: i8,
    /// Class override: 0 auto; AISC 1 compact / 2 noncompact /
    /// 3 slender; EC3 1–4 = Class 1–4.
    pub class_override: u8,
    /// Net/gross area ratio An/A (holes); 1 = no holes.
    pub net_ratio: f64,
    /// Shear-lag factor U (AISC Table D3.1).
    pub u_shear_lag: f64,
    /// Block-shear areas (mm²); 0 = block shear not checked.
    pub block_anv: f64,
    pub block_ant: f64,
    pub block_agv: f64,
    /// Ubs (1.0 uniform / 0.5 non-uniform).
    pub block_ubs: f64,
    /// Rolled/welded: −1 auto (DB sections rolled), 0 welded, 1 rolled.
    pub rolled: i8,
    /// Compression flange laterally restrained (EC3 χLT = 1; AISC Lb
    /// should then be set small by the user).
    pub flange_restrained: bool,
    pub exclude: bool,
}

impl Default for IntlMemberParam {
    fn default() -> Self {
        Self {
            member: 0,
            kx: 1.0,
            ky: 1.0,
            l0x: 0.0,
            l0y: 0.0,
            lb: 0.0,
            cb: 0.0,
            c1: 0.0,
            cm: 0.0,
            curve_major: -1,
            curve_minor: -1,
            class_override: 0,
            net_ratio: 1.0,
            u_shear_lag: 1.0,
            block_anv: 0.0,
            block_ant: 0.0,
            block_agv: 0.0,
            block_ubs: 1.0,
            rolled: -1,
            flange_restrained: false,
            exclude: false,
        }
    }
}

impl IntlMemberParam {
    pub fn is_default(&self) -> bool {
        *self
            == Self {
                member: self.member,
                ..Self::default()
            }
    }
}

/// AISC / EC3 steel design input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SteelIntlData {
    /// 0 = AISC 360-22, 1 = EN 1993-1-1.
    pub code: u8,
    /// AISC method: 0 = LRFD, 1 = ASD.
    pub method: u8,
    pub aisc_coeff: AiscCoeffMirror,
    pub ec3_coeff: Ec3CoeffMirror,
    /// AISC strength combination ids; empty = all combinations.
    pub combos_uls: Vec<u32>,
    /// EC3 strength combination ids (EN 1990 sets differ from ASCE 7,
    /// so the roles are stored per code); empty = fall back to
    /// `combos_uls` (projects saved before this field existed).
    #[serde(default)]
    pub combos_uls_ec3: Vec<u32>,
    /// Serviceability combination ids (deflection); empty = none.
    pub combos_sls: Vec<u32>,
    pub grades: Vec<IntlGradeOverride>,
    pub members: Vec<IntlMemberParam>,
    pub default_kx: f64,
    pub default_ky: f64,
}

impl Default for SteelIntlData {
    fn default() -> Self {
        Self {
            code: 0,
            method: 0,
            aisc_coeff: AiscCoeffMirror::default(),
            ec3_coeff: Ec3CoeffMirror::default(),
            combos_uls: Vec::new(),
            combos_uls_ec3: Vec::new(),
            combos_sls: Vec::new(),
            grades: Vec::new(),
            members: Vec::new(),
            default_kx: 1.0,
            default_ky: 1.0,
        }
    }
}

impl SteelIntlData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn intl_code(&self) -> IntlCode {
        if self.code == 1 {
            IntlCode::Ec3
        } else {
            IntlCode::Aisc
        }
    }
    /// Strength combination ids for the selected code.  EC3 uses its
    /// own list when set, otherwise the shared (AISC) list, so old
    /// projects keep their previous behaviour.
    pub fn strength_combos(&self) -> &[u32] {
        if self.intl_code() == IntlCode::Ec3 && !self.combos_uls_ec3.is_empty() {
            &self.combos_uls_ec3
        } else {
            &self.combos_uls
        }
    }
    pub fn aisc_method(&self) -> AiscMethod {
        if self.method == 1 {
            AiscMethod::Asd
        } else {
            AiscMethod::Lrfd
        }
    }
    pub fn param_for(&self, member: u32) -> IntlMemberParam {
        self.members
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(IntlMemberParam {
                member,
                kx: self.default_kx,
                ky: self.default_ky,
                ..Default::default()
            })
    }
    pub fn grade_override(&self, material: u32) -> Option<&IntlGradeOverride> {
        self.grades.iter().find(|g| g.material == material)
    }
    pub fn validate(&self) -> Result<(), String> {
        for p in &self.members {
            if !(p.kx > 0.0
                && p.ky > 0.0
                && p.net_ratio > 0.0
                && p.net_ratio <= 1.0
                && p.u_shear_lag > 0.0
                && p.u_shear_lag <= 1.0)
            {
                return Err(trf!(
                    "member {member}: K, An/A and U must be positive (An/A, U ≤ 1)",
                    "构件 {member}：K、An/A 与 U 必须为正（An/A、U ≤ 1）",
                    member = p.member
                ));
            }
        }
        Ok(())
    }
}

// ── Section / grade resolution ───────────────────────────────────────────

/// Member section in mm (major/minor), reusing the GB round's plate
/// geometry and adding Z / J / Cw.  Returns (section, rolled-by-default).
pub fn member_section(model: &EditModel, m: &EditMember) -> Option<(MemberSection, bool)> {
    let (gb, rolled) = section_props(model, m)?;
    let (z_major, z_minor) = plastic_moduli(gb.kind, &gb.dims);
    // J / Iw from the section values when available (FEM-refined),
    // otherwise thin-walled estimates.
    let values = m
        .section_id
        .and_then(|id| model.section_prop(id))
        .map(|s| s.values);
    let j = match values {
        Some(v) if v.j > 0.0 => v.j * 1e12,
        _ => torsion_estimate(gb.kind, &gb.dims),
    };
    let cw = match values {
        Some(v) if v.iw > 0.0 => v.iw * 1e18,
        _ => warping_estimate(gb.kind, &gb.dims, gb.iy),
    };
    let _ = SectionShape::User;
    Some((
        MemberSection {
            kind: gb.kind,
            dims: gb.dims,
            a: gb.a,
            a_net: gb.a_net,
            i_major: gb.ix,
            i_minor: gb.iy,
            s_major: gb.wx1,
            s_minor: gb.wy,
            z_major,
            z_minor,
            j,
            cw,
            aw_major: 0.0,
            aw_minor: 0.0,
            rolled,
        },
        rolled,
    ))
}

/// Resolved grade of one member.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedIntlGrade {
    pub grade_name: String,
    pub fy: f64,
    pub fu: f64,
    pub status: design_codes::time_dependent::VerificationStatus,
}

/// Resolve the grade: override → material grade → nearest grade by fy
/// (steel materials only).  `t_mm` = thickest plate (EC3 Table 3.1).
pub fn resolve_grade(
    model: &EditModel,
    data: &SteelIntlData,
    m: &EditMember,
    t_mm: f64,
) -> Option<ResolvedIntlGrade> {
    let mat = m.material.and_then(|id| model.material(id));
    let ov = m.material.and_then(|id| data.grade_override(id.0));
    let name = ov
        .map(|o| o.grade.clone())
        .filter(|g| !g.is_empty())
        .or_else(|| mat.map(|x| x.grade.clone()))
        .unwrap_or_default();
    let steel_fy = mat
        .filter(|x| x.kind == MaterialType::Steel)
        .map(|x| x.strength / 1e6)
        .filter(|fy| *fy > 0.0);
    let mut resolved = match data.intl_code() {
        IntlCode::Aisc => {
            let g = aisc360::grade(&name).or_else(|| {
                steel_fy.and_then(|fy| {
                    aisc360::GRADES
                        .iter()
                        .min_by(|a, b| (a.fy - fy).abs().total_cmp(&(b.fy - fy).abs()))
                })
            })?;
            ResolvedIntlGrade {
                grade_name: g.name.to_string(),
                fy: g.fy,
                fu: g.fu,
                status: g.status,
            }
        }
        IntlCode::Ec3 => {
            let g = en1993::grade(&name).or_else(|| {
                steel_fy.and_then(|fy| {
                    en1993::GRADES
                        .iter()
                        .min_by(|a, b| (a.fy_40 - fy).abs().total_cmp(&(b.fy_40 - fy).abs()))
                })
            })?;
            let (fy, fu) = g.values(if t_mm > 0.0 { t_mm } else { 16.0 });
            ResolvedIntlGrade {
                grade_name: g.name.to_string(),
                fy,
                fu,
                status: g.status,
            }
        }
    };
    if let Some(o) = ov {
        if o.fy > 0.0 {
            resolved.fy = o.fy;
        }
        if o.fu > 0.0 {
            resolved.fu = o.fu;
        }
    }
    Some(resolved)
}

// ── Force extraction ─────────────────────────────────────────────────────

/// Section forces at i / mid / j (N tension +, moments N·mm).
pub(crate) fn member_forces(r: &FrameAnalysisResult3D, mi: usize, len_m: f64) -> [MemberForces; 3] {
    let g = r.member_end_forces[mi];
    let n = -g[0];
    let (vy_i, vz_i, my_i, mz_i) = (g[1], g[2], -g[4], -g[5]);
    let (vy_j, vz_j, my_j, mz_j) = (-g[7], -g[8], g[10], g[11]);
    let mid = |m_i: f64, v_i: f64, v_j: f64| m_i + v_i * len_m / 2.0 + (v_j - v_i) * len_m / 8.0;
    let mk = |m_major: f64, m_minor: f64, v_major: f64, v_minor: f64| MemberForces {
        n,
        m_major: m_major * 1e3,
        m_minor: m_minor * 1e3,
        v_major,
        v_minor,
    };
    [
        mk(my_i, mz_i, vz_i, vy_i),
        mk(
            mid(my_i, vz_i, vz_j),
            mid(mz_i, -vy_i, -vy_j),
            (vz_i + vz_j) / 2.0,
            (vy_i + vy_j) / 2.0,
        ),
        mk(my_j, mz_j, vz_j, vy_j),
    ]
}

/// Chord-relative mid-point deflection ratio |δ|/L (Hermite).
pub(crate) fn deflection_ratio(r: &FrameAnalysisResult3D, mi: usize, len_m: f64) -> Option<f64> {
    let (ni, nj) = *r.member_nodes.get(mi)?;
    let (_, y, z) = r.member_local_axes(mi).ok()?;
    let u = |node: usize| -> [f64; 6] {
        let mut a = [0.0; 6];
        a.copy_from_slice(&r.displacements[node * 6..node * 6 + 6]);
        a
    };
    let (ui, uj) = (u(ni), u(nj));
    let dot = |a: [f64; 3], v: [f64; 3]| a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
    let (wi, wj) = (dot([ui[0], ui[1], ui[2]], z), dot([uj[0], uj[1], uj[2]], z));
    let (vi, vj) = (dot([ui[0], ui[1], ui[2]], y), dot([uj[0], uj[1], uj[2]], y));
    let (swi, swj) = (
        -dot([ui[3], ui[4], ui[5]], y),
        -dot([uj[3], uj[4], uj[5]], y),
    );
    let (svi, svj) = (dot([ui[3], ui[4], ui[5]], z), dot([uj[3], uj[4], uj[5]], z));
    let dw = (len_m * (swi - swj) / 8.0).abs();
    let dv = (len_m * (svi - svj) / 8.0).abs();
    let _ = (wi, wj, vi, vj);
    Some(dw.max(dv) / len_m)
}

// ── Results ──────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub struct IntlRow {
    pub member: u32,
    pub kind: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub group: u8,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    /// Design position: 0 i, 1 mid, 2 j.
    pub position: u8,
    pub detail: Vec<(&'static str, f64)>,
}

impl IntlRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct IntlMemberSummary {
    pub member: u32,
    pub grade: String,
    pub class_label: String,
    pub governing_label: String,
    pub governing_clause: String,
    pub ratio: f64,
    pub combo: String,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct IntlResults {
    pub code_label: String,
    pub method_label: String,
    pub rows: Vec<IntlRow>,
    pub members: Vec<IntlMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl IntlResults {
    pub fn n_ng(&self) -> usize {
        self.members.iter().filter(|m| m.ratio > 1.0).count()
    }
    pub fn member_ratios_for(&self, group: Option<u8>) -> HashMap<u32, f64> {
        let mut out: HashMap<u32, f64> = HashMap::new();
        for r in &self.rows {
            if group.is_none_or(|g| r.group == g) {
                let e = out.entry(r.member).or_insert(0.0);
                *e = e.max(r.ratio);
            }
        }
        out
    }
    pub fn report_markdown(&self, data: &SteelIntlData) -> String {
        let mut s = String::new();
        s.push_str(&format!(
            "# Steel design check — {} ({})\n\n",
            self.code_label, self.method_label
        ));
        s.push_str(
            "Load combinations are user-defined: LRFD and ASD use different \
             combination sets (ASCE 7), EC3 combinations follow EN 1990. \
             Verify the selected combinations match the method.\n\n",
        );
        s.push_str(&format!(
            "Members checked: {} · NG: {} · skipped (non-steel / excluded): {}\n\n",
            self.members.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str(crate::DEFLECTION_CHORD_NOTE);
        s.push_str("| Member | Grade | Class | Governing check | Clause | Ratio | Combination | Result |\n");
        s.push_str("|---|---|---|---|---|---|---|---|\n");
        for m in &self.members {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {} | {:.3} | {} | {} |\n",
                m.member,
                m.grade,
                m.class_label,
                m.governing_label,
                m.governing_clause,
                m.ratio,
                m.combo,
                if m.ratio <= 1.0 { "OK" } else { "**NG**" }
            ));
        }
        s.push_str("\n## Governing rows per check\n\n");
        s.push_str(
            "| Member | Check | Clause | Demand | Capacity | Ratio | Combination | Position |\n",
        );
        s.push_str("|---|---|---|---|---|---|---|---|\n");
        for r in &self.rows {
            s.push_str(&format!(
                "| {} | {} | {} | {:.4} | {:.4} | {:.3} | {} | {} |\n",
                r.member,
                r.label,
                r.clause,
                r.demand,
                r.capacity,
                r.ratio,
                r.combo,
                ["i", "mid", "j"][r.position as usize]
            ));
        }
        let mut warns: Vec<&str> = self.warnings.iter().map(|w| w.as_str()).collect();
        for m in &self.members {
            for w in &m.warnings {
                if !warns.contains(&w.as_str()) {
                    warns.push(w.as_str());
                }
            }
        }
        if !warns.is_empty() {
            s.push_str("\n## Warnings\n\n");
            for w in warns {
                s.push_str(&format!("- {w}\n"));
            }
        }
        let _ = data;
        s.push_str(match data.intl_code() {
            IntlCode::Aisc => {
                "\nNotes: torsional/flexural-torsional buckling (E4), single-angle \
                 provisions (E5/F10), tee flexure (F9), F4/F5 Rpc/Rpg, tension-field \
                 shear, fatigue and connections beyond J4.3 block shear are not \
                 modelled in this round. Values marked partial in the GUI should be \
                 re-checked against the printed specification.\n"
            }
            IntlCode::Ec3 => {
                "\nNotes: Class 4 effective sections and shear buckling \
                 (EN 1993-1-5), torsional buckling (6.3.1.4), torsion (6.2.7), \
                 the 6.3.2.3 rolled-section LTB case, Annex A interaction factors, \
                 fatigue and connections are not modelled in this round. \
                 Interaction factors use Annex B Method 2. Values marked partial \
                 in the GUI should be re-checked against the printed standard and \
                 the National Annex.\n"
            }
        });
        s
    }
}

/// Run the AISC / EC3 steel design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<IntlResults, String> {
    let data = &model.loads().steel_intl;
    data.validate()?;
    let code = data.intl_code();
    let method = data.aisc_method();
    let aisc_c = data.aisc_coeff.to_crate();
    let ec3_c = data.ec3_coeff.to_crate();
    let strength = data.strength_combos();
    let uls: Vec<_> = an
        .combinations
        .iter()
        .filter(|c| strength.is_empty() || strength.contains(&c.combination.0))
        .collect();
    if uls.is_empty() {
        return Err(trf!(
            "no design combinations: define load combinations first",
            "没有设计组合：请先定义荷载组合"
        ));
    }
    let sls: Vec<_> = an
        .combinations
        .iter()
        .filter(|c| data.combos_sls.contains(&c.combination.0))
        .collect();
    let mut out = IntlResults {
        code_label: code.label().to_string(),
        method_label: match code {
            IntlCode::Aisc => method.label().to_string(),
            IntlCode::Ec3 => "γM0/γM1".to_string(),
        },
        ..Default::default()
    };
    for (mi, m) in model.members().iter().enumerate() {
        let par_in = data.param_for(m.id.0);
        if par_in.exclude {
            out.n_skipped += 1;
            continue;
        }
        let Some((mut sec, rolled_default)) = member_section(model, m) else {
            out.n_skipped += 1;
            continue;
        };
        let Some(gr) = resolve_grade(model, data, m, sec.dims.t_max()) else {
            out.n_skipped += 1;
            continue;
        };
        sec.a_net = sec.a * par_in.net_ratio;
        sec.rolled = match par_in.rolled {
            0 => false,
            1 => true,
            _ => rolled_default,
        };
        let len_m = model.member_length(m.id).unwrap_or(0.0);
        if len_m <= 0.0 {
            out.n_skipped += 1;
            continue;
        }
        let len_mm = len_m * 1e3;
        let kl_major = if par_in.l0x > 0.0 {
            par_in.l0x * 1e3
        } else {
            par_in.kx * len_mm
        };
        let kl_minor = if par_in.l0y > 0.0 {
            par_in.l0y * 1e3
        } else {
            par_in.ky * len_mm
        };
        let lb = if par_in.lb > 0.0 {
            par_in.lb * 1e3
        } else {
            len_mm
        };
        let h_b = if sec.dims.b > 0.0 {
            sec.dims.h / sec.dims.b
        } else {
            0.0
        };
        let (auto_cy, auto_cz) = en1993::default_curves(
            sec.kind,
            sec.rolled,
            h_b,
            sec.dims.tf,
            gr.grade_name == "S460",
        );
        let curve = |v: i8, auto: Ec3Curve| Ec3Curve::from_i8(v).unwrap_or(auto);
        let mut best: HashMap<&'static str, IntlRow> = HashMap::new();
        let mut member_warnings: Vec<String> = Vec::new();
        let mut class_label = String::new();
        let consider = |checks: &[MemberCheck],
                        combo: &str,
                        pos: u8,
                        best: &mut HashMap<&'static str, IntlRow>| {
            for c in checks {
                let row = IntlRow {
                    member: m.id.0,
                    kind: c.kind,
                    label: c.label,
                    clause: c.clause,
                    group: c.group,
                    ratio: c.ratio,
                    demand: c.demand,
                    capacity: c.capacity,
                    combo: combo.to_string(),
                    position: pos,
                    detail: c.detail.clone(),
                };
                match best.get(c.kind) {
                    Some(old) if old.ratio >= row.ratio => {}
                    _ => {
                        best.insert(c.kind, row);
                    }
                }
            }
        };
        for combo in &uls {
            let sides: Vec<(&FrameAnalysisResult3D, String)> = match &combo.min {
                Some(mn) => vec![
                    (&combo.result, format!("{} (max)", combo.name)),
                    (mn, format!("{} (min)", combo.name)),
                ],
                None => vec![(&combo.result, combo.name.clone())],
            };
            for (r, label) in sides {
                if mi >= r.member_end_forces.len() {
                    continue;
                }
                let forces = member_forces(r, mi, len_m);
                let cb = if par_in.cb > 0.0 {
                    par_in.cb.min(aisc_c.cb_cap)
                } else {
                    aisc360::cb_from_moments(
                        forces[0].m_major,
                        forces[1].m_major,
                        forces[2].m_major,
                        &aisc_c,
                    )
                };
                let cm_major = if par_in.cm > 0.0 {
                    par_in.cm
                } else {
                    en1993::cm_from_end_moments(forces[0].m_major, forces[2].m_major)
                };
                let cm_minor = if par_in.cm > 0.0 {
                    par_in.cm
                } else {
                    en1993::cm_from_end_moments(forces[0].m_minor, forces[2].m_minor)
                };
                for (pos, fc) in forces.iter().enumerate() {
                    let res = match code {
                        IntlCode::Aisc => {
                            let par = aisc360::MemberParams {
                                kl_major,
                                kl_minor,
                                lb,
                                length: len_mm,
                                cb,
                                u_shear_lag: par_in.u_shear_lag,
                                block_anv: par_in.block_anv,
                                block_ant: par_in.block_ant,
                                block_agv: par_in.block_agv,
                                block_ubs: par_in.block_ubs,
                                class_override: match par_in.class_override {
                                    1 => Some(aisc360::ElementClass::Compact),
                                    2 => Some(aisc360::ElementClass::Noncompact),
                                    3 => Some(aisc360::ElementClass::Slender),
                                    _ => None,
                                },
                            };
                            aisc360::check_member(
                                &sec, &par, fc, gr.fy, gr.fu, method, None, &aisc_c,
                            )
                        }
                        IntlCode::Ec3 => {
                            let par = en1993::MemberParams {
                                lcr_major: kl_major,
                                lcr_minor: kl_minor,
                                lcr_lt: lb,
                                curve_major: curve(par_in.curve_major, auto_cy),
                                curve_minor: curve(par_in.curve_minor, auto_cz),
                                c1: if par_in.c1 > 0.0 {
                                    par_in.c1
                                } else {
                                    ec3_c.c1_default
                                },
                                cm_major,
                                cm_minor,
                                cm_lt: cm_major,
                                class_override: Ec3Class::from_u8(par_in.class_override),
                                flange_restrained: par_in.flange_restrained,
                            };
                            en1993::check_member(&sec, &par, fc, gr.fy, gr.fu, None, &ec3_c)
                        }
                    };
                    if class_label.is_empty() || res.class_label.len() > class_label.len() {
                        class_label = res.class_label.clone();
                    }
                    for w in &res.warnings {
                        let w = w.to_string();
                        if !member_warnings.contains(&w) {
                            member_warnings.push(w);
                        }
                    }
                    consider(&res.checks, &label, pos as u8, &mut best);
                }
            }
        }
        // Deflection from serviceability combinations.
        let defl_den = match code {
            IntlCode::Aisc => aisc_c.defl_limit_den,
            IntlCode::Ec3 => ec3_c.defl_limit_den,
        };
        for combo in &sls {
            let sides: Vec<(&FrameAnalysisResult3D, String)> = match &combo.min {
                Some(mn) => vec![
                    (&combo.result, format!("{} (max)", combo.name)),
                    (mn, format!("{} (min)", combo.name)),
                ],
                None => vec![(&combo.result, combo.name.clone())],
            };
            for (r, label) in sides {
                if let Some(dr) = deflection_ratio(r, mi, len_m) {
                    let (kind, clause) = match code {
                        IntlCode::Aisc => ("aisc.deflection", "SLS (user)"),
                        IntlCode::Ec3 => ("ec3.deflection", "SLS (§7, user)"),
                    };
                    let row = IntlRow {
                        member: m.id.0,
                        kind,
                        label: "Deflection limit",
                        clause,
                        group: 5,
                        ratio: dr * defl_den,
                        demand: dr,
                        capacity: 1.0 / defl_den,
                        combo: label,
                        position: 1,
                        detail: vec![("|δ|/L", dr), ("L/n", defl_den)],
                    };
                    match best.get(kind) {
                        Some(old) if old.ratio >= row.ratio => {}
                        _ => {
                            best.insert(kind, row);
                        }
                    }
                }
            }
        }
        let mut rows: Vec<IntlRow> = best.into_values().collect();
        rows.sort_by_key(|r| (r.group, r.kind));
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.members.push(IntlMemberSummary {
            member: m.id.0,
            grade: gr.grade_name.clone(),
            class_label,
            governing_label: governing
                .as_ref()
                .map_or("—".into(), |g| g.label.to_string()),
            governing_clause: governing
                .as_ref()
                .map_or("—".into(), |g| g.clause.to_string()),
            ratio: governing.as_ref().map_or(0.0, |g| g.ratio),
            combo: governing.map_or(String::new(), |g| g.combo),
            warnings: member_warnings,
        });
        out.rows.append(&mut rows);
    }
    if out.members.is_empty() {
        out.warnings.push(trf!(
            "no steel members found (assign a steel material and section first)",
            "没有找到钢构件（请先赋予钢材材料和截面）"
        ));
    }
    let _ = ShapeKind::I;
    Ok(out)
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Steel frame demo for AISC/EC3: 2 bays × 3 storeys, ASTM A992,
/// H columns / I beams, DL / LL / Wind cases with LRFD, ASD, EN 1990
/// and SLS combinations.  Strength roles are per code: AISC defaults
/// to the LRFD set, EC3 to EN 1990 1.35G+1.5Q (switch code/method
/// and combination roles in the GUI).  The beam flange is 250 mm wide
/// so the demo passes both codes (with the former 200 mm flange the
/// EC3 LTB ratio was 1.25 under LRFD combinations and would be
/// higher still under 1.35G+1.5Q, whose factored gravity load
/// exceeds 1.2D+1.6L for this DL/LL split).
pub fn steel_intl_demo_frame() -> EditModel {
    use crate::edit_model::{LoadCaseId, MemberId, NodeId, SupportSpec};
    use crate::properties::{MATERIAL_DB, MaterialId, MaterialProp};
    use crate::properties::{SectionShape, UserShape};
    let mut m = EditModel::new();
    let row = MATERIAL_DB
        .iter()
        .find(|r| r.standard == "ASTM" && r.grade == "A992")
        .unwrap();
    let mat = m
        .add_material(MaterialProp::from_db(MaterialId(0), row))
        .unwrap();
    let col_sec = m
        .add_section(
            "H400x200x8x13",
            SectionShape::User(UserShape::I {
                h: 0.400,
                b: 0.200,
                tw: 0.008,
                tf: 0.013,
            }),
        )
        .unwrap();
    let beam_sec = m
        .add_section(
            "I500x250x10x16",
            SectionShape::User(UserShape::I {
                h: 0.500,
                b: 0.250,
                tw: 0.010,
                tf: 0.016,
            }),
        )
        .unwrap();
    let (bay, storey, ns) = (7.5, 3.6, 3usize);
    let mut grid = vec![vec![NodeId(0); 3]; ns + 1];
    for (k, row) in grid.iter_mut().enumerate() {
        for (i, n) in row.iter_mut().enumerate() {
            *n = m.add_node(i as f64 * bay, 0.0, k as f64 * storey).unwrap();
        }
    }
    let mut columns: Vec<MemberId> = Vec::new();
    let mut beams: Vec<MemberId> = Vec::new();
    for k in 1..=ns {
        for i in 0..3 {
            columns.push(m.add_member(grid[k - 1][i], grid[k][i]).unwrap());
        }
        for i in 0..2 {
            let (a, b) = (grid[k][i], grid[k][i + 1]);
            let (pa, pb) = (m.node(a).unwrap().clone(), m.node(b).unwrap().clone());
            let mid = m.add_node((pa.x + pb.x) / 2.0, 0.0, pa.z).unwrap();
            beams.push(m.add_member(a, mid).unwrap());
            beams.push(m.add_member(mid, b).unwrap());
        }
    }
    for &n in &grid[0] {
        m.set_support(n, SupportSpec::fixed()).unwrap();
    }
    m.assign_properties(&columns, Some(mat), Some(col_sec))
        .unwrap();
    m.assign_properties(&beams, Some(mat), Some(beam_sec))
        .unwrap();
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    let ll = m.add_load_case("LL").unwrap();
    let wind = m.add_load_case("Wind").unwrap();
    use crate::edit_model::MemberUniformLoad3D;
    m.set_active_case(LoadCaseId(0)).unwrap();
    for &id in &beams {
        m.set_member_uniform_load(id, MemberUniformLoad3D::new(0.0, 0.0, -18e3))
            .unwrap();
    }
    m.set_active_case(ll).unwrap();
    for &id in &beams {
        m.set_member_uniform_load(id, MemberUniformLoad3D::new(0.0, 0.0, -12e3))
            .unwrap();
    }
    m.set_active_case(wind).unwrap();
    for row in &grid[1..=ns] {
        m.set_nodal_load(
            row[0],
            crate::edit_model::NodalLoadSpec::new(28e3, 0.0, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();
    }
    m.set_active_case(LoadCaseId(0)).unwrap();
    // ASCE 7-style sets (editable): LRFD 1.2D+1.6L, 1.2D+1.0W+0.5L;
    // ASD D+L, D+0.6W; EN 1990 ULS 1.35G+1.5Q (DL = G incl. self
    // weight, LL = Q); SLS D+L.  Default roles: LRFD strength for
    // AISC, EN 1990 strength for EC3, SLS deflection for both.
    use crate::edit_model::ComboTerm;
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
    let lrfd1 = mk(&mut m, "LRFD1", &[(LoadCaseId(0), 1.2), (ll, 1.6)]);
    let lrfd2 = mk(
        &mut m,
        "LRFD2",
        &[(LoadCaseId(0), 1.2), (wind, 1.0), (ll, 0.5)],
    );
    let _asd1 = mk(&mut m, "ASD1", &[(LoadCaseId(0), 1.0), (ll, 1.0)]);
    let _asd2 = mk(&mut m, "ASD2", &[(LoadCaseId(0), 1.0), (wind, 0.6)]);
    let en1990 = mk(&mut m, "EN1990-ULS", &[(LoadCaseId(0), 1.35), (ll, 1.5)]);
    let sls = mk(&mut m, "SLS", &[(LoadCaseId(0), 1.0), (ll, 1.0)]);
    m.edit_loads(|l| {
        l.steel_intl.combos_uls = vec![lrfd1, lrfd2];
        l.steel_intl.combos_uls_ec3 = vec![en1990];
        l.steel_intl.combos_sls = vec![sls];
        for &id in &columns {
            l.steel_intl.members.push(IntlMemberParam {
                member: id.0,
                kx: 1.2,
                ..Default::default()
            });
        }
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "steel_intl_design_tests.rs"]
mod tests;
