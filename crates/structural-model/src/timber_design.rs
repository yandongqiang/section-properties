//! Civil NX *Design › Timber Design* to GB 50005-2017 and
//! EN 1995-1-1 (Eurocode 5) (legacy-rewrite round 4, 2026-12; the
//! legacy-main implementation was reference only for scope).
//!
//! [`TimberData`] (saved in `LoadsData::timber`) holds the chosen
//! code, editable coefficients of both codes, service class and
//! load-duration class (EN 1995 kmod/kdef), design combinations
//! (strength / serviceability roles), per-material grade overrides
//! and per-member parameters (K / unbraced lengths, net area,
//! exclusion).  [`run`] mirrors the steel rounds: forces at i / mid /
//! j from every strength combination (max and min sides), governing
//! row per member and check kind, deflection from serviceability
//! combinations (chord-relative, creep multiplier for EN 1995).
//!
//! Members are recognised by a timber grade override, a material
//! grade matching a code grade/class name, or — when the user assigns
//! a grade override — any material.  Sections should be solid
//! rectangular / round; other shapes use gross properties with a
//! warning (partial).

use std::collections::HashMap;

use design_codes::timber::{self, LoadDuration, TimberParams, TimberSection};
use serde::{Deserialize, Serialize};

use crate::app_state::AnalysisResult;
use crate::edit_model::{EditMember, EditModel};
use crate::steel_design::section_props;
use crate::steel_intl_design::{deflection_ratio, member_forces};
use nx_i18n::trf;

// ── Coefficient mirrors (serde) ──────────────────────────────────────────

macro_rules! coeff_mirror {
    ($name:ident, $module:ident, $coeff:ident, [$($f:ident),* $(,)?]) => {
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct $name { $(pub $f: f64,)* }
        impl Default for $name {
            fn default() -> Self { Self::from($module::$coeff::default()) }
        }
        impl From<$module::$coeff> for $name {
            fn from(c: $module::$coeff) -> Self { Self { $($f: c.$f,)* } }
        }
        impl $name {
            pub fn to_crate(&self) -> $module::$coeff {
                $module::$coeff { $($f: self.$f,)* }
            }
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
        }
    };
}

coeff_mirror!(
    GbTimberCoeffMirror,
    timber,
    GbCoefficients,
    [
        adj_permanent,
        adj_environment,
        adj_duration,
        phi_knee,
        phi_den,
        phi_num,
        phi_form,
        phi_ac,
        phi_bc,
        phi_cc,
        phi_beta,
        phi_ek_fck,
        phi_l_m,
        phi_l_a,
        phi_l_b,
        e0_ratio,
        lambda_limit_comp,
        lambda_limit_tens,
        defl_limit_den,
    ]
);

coeff_mirror!(
    Ec5CoeffMirror,
    timber,
    Ec5Coefficients,
    [
        gamma_m,
        beta_c,
        k_m,
        k_cr,
        kh_ref_depth,
        kh_exponent,
        kh_cap,
        crit_factor,
        lef_factor,
        lambda_limit,
        defl_limit_den,
        creep_mult,
    ]
);

// ── Input data ───────────────────────────────────────────────────────────

/// Timber design code selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimberCode {
    Gb50005,
    Ec5,
}

impl TimberCode {
    pub fn label(self) -> &'static str {
        match self {
            TimberCode::Gb50005 => "GB 50005-2017",
            TimberCode::Ec5 => "EN 1995-1-1 (Eurocode 5)",
        }
    }
}

/// Per-material grade override.  Strength overrides of 0 = table.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TimberGradeOverride {
    pub material: u32,
    /// Grade/class name in the selected code (TC13… / C24…);
    /// empty = from the material.
    pub grade: String,
    /// GB: fm override; EC5: fm,k override (MPa).
    pub fm: f64,
    /// GB: fc override; EC5: fc,0,k override (MPa).
    pub fc: f64,
    /// GB: ft override; EC5: ft,0,k override (MPa).
    pub ft: f64,
    /// GB: fv override; EC5: fv,k override (MPa).
    pub fv: f64,
    /// E override (MPa).
    pub e: f64,
}

impl Default for TimberGradeOverride {
    fn default() -> Self {
        Self {
            material: 0,
            grade: String::new(),
            fm: 0.0,
            fc: 0.0,
            ft: 0.0,
            fv: 0.0,
            e: 0.0,
        }
    }
}

/// Per-member design parameters.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TimberMemberParam {
    pub member: u32,
    pub kx: f64,
    pub ky: f64,
    /// Explicit effective lengths (m); 0 = K × member length.
    pub l0x: f64,
    pub l0y: f64,
    /// Lateral unbraced length Lb (m); 0 = member length.
    pub lb: f64,
    /// Net/gross area ratio An/A (notches/holes); 1 = none.
    pub net_ratio: f64,
    /// Slenderness limit override; 0 = coefficient default.
    pub lambda_limit: f64,
    /// GB Table 5.1.4 material category: 0 = auto from grade,
    /// 1..4 = GbMaterialCategory::ALL index + 1.
    pub gb_category: u8,
    /// GB §5.1.3 notch kind: 0 none, 1 not at edge, 2 edge
    /// symmetric, 3 edge asymmetric.
    pub notch: u8,
    pub exclude: bool,
}

impl Default for TimberMemberParam {
    fn default() -> Self {
        Self {
            member: 0,
            kx: 1.0,
            ky: 1.0,
            l0x: 0.0,
            l0y: 0.0,
            lb: 0.0,
            net_ratio: 1.0,
            lambda_limit: 0.0,
            gb_category: 0,
            notch: 0,
            exclude: false,
        }
    }
}

impl TimberMemberParam {
    pub fn is_default(&self) -> bool {
        *self
            == Self {
                member: self.member,
                ..Self::default()
            }
    }
}

/// Timber design input.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TimberData {
    /// 0 = GB 50005-2017, 1 = EN 1995-1-1.
    pub code: u8,
    /// EN 1995 service class 1/2/3.
    pub service_class: u8,
    /// EN 1995 load-duration class index (see LoadDuration::ALL).
    pub load_duration: u8,
    /// kmod override; 0 = Table 3.1 by service/duration class.
    pub kmod_override: f64,
    pub gb_coeff: GbTimberCoeffMirror,
    pub ec5_coeff: Ec5CoeffMirror,
    /// Strength combination ids; empty = all combinations.
    pub combos_uls: Vec<u32>,
    /// Serviceability combination ids (deflection); empty = none.
    pub combos_sls: Vec<u32>,
    pub grades: Vec<TimberGradeOverride>,
    pub members: Vec<TimberMemberParam>,
    pub default_kx: f64,
    pub default_ky: f64,
}

impl Default for TimberData {
    fn default() -> Self {
        Self {
            code: 0,
            service_class: 1,
            load_duration: 2, // medium-term
            kmod_override: 0.0,
            gb_coeff: GbTimberCoeffMirror::default(),
            ec5_coeff: Ec5CoeffMirror::default(),
            combos_uls: Vec::new(),
            combos_sls: Vec::new(),
            grades: Vec::new(),
            members: Vec::new(),
            default_kx: 1.0,
            default_ky: 1.0,
        }
    }
}

impl TimberData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn timber_code(&self) -> TimberCode {
        if self.code == 1 {
            TimberCode::Ec5
        } else {
            TimberCode::Gb50005
        }
    }
    pub fn duration(&self) -> LoadDuration {
        LoadDuration::from_u8(self.load_duration)
    }
    pub fn kmod(&self) -> f64 {
        if self.kmod_override > 0.0 {
            self.kmod_override
        } else {
            timber::kmod_solid(self.service_class, self.duration())
        }
    }
    pub fn kdef(&self) -> f64 {
        timber::kdef_solid(self.service_class)
    }
    /// EC5 final-deformation multiplier (1 + kdef, or the editable
    /// coefficient when set).
    pub fn creep_multiplier(&self) -> f64 {
        if self.ec5_coeff.creep_mult > 0.0 {
            self.ec5_coeff.creep_mult
        } else {
            1.0 + self.kdef()
        }
    }
    pub fn param_for(&self, member: u32) -> TimberMemberParam {
        self.members
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(TimberMemberParam {
                member,
                kx: self.default_kx,
                ky: self.default_ky,
                ..Default::default()
            })
    }
    pub fn grade_override(&self, material: u32) -> Option<&TimberGradeOverride> {
        self.grades.iter().find(|g| g.material == material)
    }
    pub fn validate(&self) -> Result<(), String> {
        for p in &self.members {
            if !(p.kx > 0.0 && p.ky > 0.0 && p.net_ratio > 0.0 && p.net_ratio <= 1.0) {
                return Err(trf!(
                    "member {member}: K and An/A must be positive (An/A ≤ 1)",
                    "构件 {member}：K 与 An/A 必须为正（An/A ≤ 1）",
                    member = p.member
                ));
            }
        }
        Ok(())
    }
}

// ── Section / grade resolution ───────────────────────────────────────────

/// Timber section (mm) of a model member from its section values.
pub fn timber_section(model: &EditModel, m: &EditMember) -> Option<TimberSection> {
    let (gb, _rolled) = section_props(model, m)?;
    Some(TimberSection {
        b: gb.dims.b,
        h: gb.dims.h,
        a: gb.a,
        a_net: gb.a_net,
        i_major: gb.ix,
        i_minor: gb.iy,
        s_major: gb.wx1,
        s_minor: gb.wy,
        round: gb.kind == design_codes::gb50017::ShapeKind::SolidCircle,
    })
}

/// Resolved grade/class of one member (values after overrides).
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedTimberGrade {
    pub grade_name: String,
    pub gb: Option<timber::GbTimberGrade>,
    pub ec5: Option<timber::Ec5Class>,
    pub status: design_codes::time_dependent::VerificationStatus,
}

pub fn resolve_grade(
    model: &EditModel,
    data: &TimberData,
    m: &EditMember,
) -> Option<ResolvedTimberGrade> {
    let mat = m.material.and_then(|id| model.material(id));
    let ov = m.material.and_then(|id| data.grade_override(id.0));
    let name = ov
        .map(|o| o.grade.clone())
        .filter(|g| !g.is_empty())
        .or_else(|| mat.map(|x| x.grade.clone()))
        .unwrap_or_default();
    match data.timber_code() {
        TimberCode::Gb50005 => {
            let mut g = *timber::gb_grade(&name)?;
            if let Some(o) = ov {
                if o.fm > 0.0 {
                    g.fm = o.fm;
                }
                if o.fc > 0.0 {
                    g.fc = o.fc;
                }
                if o.ft > 0.0 {
                    g.ft = o.ft;
                }
                if o.fv > 0.0 {
                    g.fv = o.fv;
                }
                if o.e > 0.0 {
                    g.e = o.e;
                }
            }
            Some(ResolvedTimberGrade {
                grade_name: g.name.to_string(),
                status: g.status,
                gb: Some(g),
                ec5: None,
            })
        }
        TimberCode::Ec5 => {
            let mut g = *timber::ec5_class(&name)?;
            if let Some(o) = ov {
                if o.fm > 0.0 {
                    g.fm_k = o.fm;
                }
                if o.fc > 0.0 {
                    g.fc0_k = o.fc;
                }
                if o.ft > 0.0 {
                    g.ft0_k = o.ft;
                }
                if o.fv > 0.0 {
                    g.fv_k = o.fv;
                }
                if o.e > 0.0 {
                    g.e0_mean = o.e;
                    g.e0_05 = o.e * 0.67;
                }
            }
            Some(ResolvedTimberGrade {
                grade_name: g.name.to_string(),
                status: g.status,
                gb: None,
                ec5: Some(g),
            })
        }
    }
}

// ── Results ──────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq)]
pub struct TimberRow {
    pub member: u32,
    pub kind: &'static str,
    pub label: &'static str,
    pub clause: &'static str,
    pub group: u8,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub position: u8,
    pub detail: Vec<(&'static str, f64)>,
}

impl TimberRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct TimberMemberSummary {
    pub member: u32,
    pub grade: String,
    pub governing_label: String,
    pub governing_clause: String,
    pub ratio: f64,
    pub combo: String,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TimberResults {
    pub code_label: String,
    pub rows: Vec<TimberRow>,
    pub members: Vec<TimberMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl TimberResults {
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
    pub fn report_markdown(&self, data: &TimberData) -> String {
        let mut s = String::new();
        s.push_str(&format!("# Timber design check — {}\n\n", self.code_label));
        s.push_str(
            "Load combinations are user-defined and are not generated or \
             verified here; select the combinations of the chosen code.\n\n",
        );
        if data.timber_code() == TimberCode::Ec5 {
            s.push_str(&format!(
                "Service class {}, load-duration {}, kmod = {:.2}, kdef = {:.1}.\n\n",
                data.service_class,
                data.duration().label(),
                data.kmod(),
                timber::kdef_solid(data.service_class)
            ));
        }
        s.push_str(&format!(
            "Members checked: {} · NG: {} · skipped (no timber grade / excluded): {}\n\n",
            self.members.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str(crate::DEFLECTION_CHORD_NOTE);
        s.push_str(
            "| Member | Grade | Governing check | Clause | Ratio | Combination | Result |\n",
        );
        s.push_str("|---|---|---|---|---|---|---|\n");
        for m in &self.members {
            s.push_str(&format!(
                "| {} | {} | {} | {} | {:.3} | {} | {} |\n",
                m.member,
                m.grade,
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
        s.push_str(match data.timber_code() {
            TimberCode::Gb50005 => {
                "\nNotes: §5.1.4 stability factor φ (Table 5.1.4, §5.1.5 kl, \
                 §5.1.3 notch A0) verified against the printed standard; \
                 Ek/fck for dimension/import and glulam is Appendix E \
                 (default 300, partial). Grade design values and \
                 adjustment factors are partial (reprint sources). Beam \
                 lateral stability φl uses a critical-stress form \
                 (partial). Timber connections (Ch. 6) and fire design \
                 are not modelled in this round.\n"
            }
            TimberCode::Ec5 => {
                "\nNotes: EN 338 class values and kmod/kdef tables are \
                 verified-secondary; γM is the recommended value — a \
                 National Annex may differ. Notches/holes beyond An/A, \
                 tapered/curved beams (§6.4), connections (§8), fire and \
                 vibration (§7.3) are not modelled in this round.\n"
            }
        });
        s
    }
}

/// Run the timber design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<TimberResults, String> {
    let data = &model.loads().timber;
    data.validate()?;
    let code = data.timber_code();
    let gb_c = data.gb_coeff.to_crate();
    let ec5_c = data.ec5_coeff.to_crate();
    let uls: Vec<_> = an
        .combinations
        .iter()
        .filter(|c| data.combos_uls.is_empty() || data.combos_uls.contains(&c.combination.0))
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
    let mut out = TimberResults {
        code_label: code.label().to_string(),
        ..Default::default()
    };
    for (mi, m) in model.members().iter().enumerate() {
        let par_in = data.param_for(m.id.0);
        if par_in.exclude {
            out.n_skipped += 1;
            continue;
        }
        let Some(mut sec) = timber_section(model, m) else {
            out.n_skipped += 1;
            continue;
        };
        let Some(gr) = resolve_grade(model, data, m) else {
            out.n_skipped += 1;
            continue;
        };
        sec.a_net = sec.a * par_in.net_ratio;
        let len_m = model.member_length(m.id).unwrap_or(0.0);
        if len_m <= 0.0 {
            out.n_skipped += 1;
            continue;
        }
        let len_mm = len_m * 1e3;
        let par = TimberParams {
            l0_major: if par_in.l0x > 0.0 {
                par_in.l0x * 1e3
            } else {
                par_in.kx * len_mm
            },
            l0_minor: if par_in.l0y > 0.0 {
                par_in.l0y * 1e3
            } else {
                par_in.ky * len_mm
            },
            lb: if par_in.lb > 0.0 {
                par_in.lb * 1e3
            } else {
                len_mm
            },
            length: len_mm,
            lambda_limit: par_in.lambda_limit,
            gb_category: timber::GbMaterialCategory::from_u8(par_in.gb_category),
            notch: par_in.notch,
        };
        let mut best: HashMap<&'static str, TimberRow> = HashMap::new();
        let mut member_warnings: Vec<String> = Vec::new();
        for combo in &uls {
            let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> = match &combo.min
            {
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
                for (pos, fc) in forces.iter().enumerate() {
                    let res = match code {
                        TimberCode::Gb50005 => {
                            timber::gb_check_member(&sec, &par, fc, &gr.gb.unwrap(), &gb_c)
                        }
                        TimberCode::Ec5 => timber::ec5_check_member(
                            &sec,
                            &par,
                            fc,
                            &gr.ec5.unwrap(),
                            data.kmod(),
                            &ec5_c,
                        ),
                    };
                    for w in &res.warnings {
                        let w = w.to_string();
                        if !member_warnings.contains(&w) {
                            member_warnings.push(w);
                        }
                    }
                    for c in &res.checks {
                        let row = TimberRow {
                            member: m.id.0,
                            kind: c.kind,
                            label: c.label,
                            clause: c.clause,
                            group: c.group,
                            ratio: c.ratio,
                            demand: c.demand,
                            capacity: c.capacity,
                            combo: label.clone(),
                            position: pos as u8,
                            detail: c.detail.clone(),
                        };
                        match best.get(c.kind) {
                            Some(old) if old.ratio >= row.ratio => {}
                            _ => {
                                best.insert(c.kind, row);
                            }
                        }
                    }
                }
            }
        }
        // Deflection from serviceability combinations.
        let (defl_den, creep) = match code {
            TimberCode::Gb50005 => (gb_c.defl_limit_den, 1.0),
            TimberCode::Ec5 => (
                ec5_c.defl_limit_den,
                if ec5_c.creep_mult > 0.0 {
                    ec5_c.creep_mult
                } else {
                    1.0 + timber::kdef_solid(data.service_class)
                },
            ),
        };
        for combo in &sls {
            let sides: Vec<(&structural_analysis::FrameAnalysisResult3D, String)> = match &combo.min
            {
                Some(mn) => vec![
                    (&combo.result, format!("{} (max)", combo.name)),
                    (mn, format!("{} (min)", combo.name)),
                ],
                None => vec![(&combo.result, combo.name.clone())],
            };
            for (r, label) in sides {
                if let Some(dr) = deflection_ratio(r, mi, len_m) {
                    let (kind, clause) = match code {
                        TimberCode::Gb50005 => ("gb50005.deflection", "§5.2 (user limit)"),
                        TimberCode::Ec5 => ("ec5.deflection", "§7.2 (user limit)"),
                    };
                    let row = TimberRow {
                        member: m.id.0,
                        kind,
                        label: "Deflection limit",
                        clause,
                        group: 5,
                        ratio: dr * defl_den * creep,
                        demand: dr * creep,
                        capacity: 1.0 / defl_den,
                        combo: label,
                        position: 1,
                        detail: vec![("|δ|/L", dr), ("L/n", defl_den), ("creep×", creep)],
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
        let mut rows: Vec<TimberRow> = best.into_values().collect();
        rows.sort_by_key(|r| (r.group, r.kind));
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.members.push(TimberMemberSummary {
            member: m.id.0,
            grade: gr.grade_name.clone(),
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
            "no timber members found (assign a timber grade in Timber Material first)",
            "没有找到木构件（请先在木材材料中赋予木材等级）"
        ));
    }
    Ok(out)
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Timber frame demo: 2 bays × 2 storeys, solid rectangular columns
/// 200×200 and beams 150×300, TC13 / C24 material, DL / LL cases with
/// ULS + SLS combinations (switch code in the GUI).
pub fn timber_demo_frame() -> EditModel {
    use crate::edit_model::{
        ComboTerm, LoadCaseId, MemberId, MemberUniformLoad3D, NodeId, SupportSpec,
    };
    use crate::properties::{MaterialId, MaterialProp, SectionShape, UserShape};
    use design_codes::materials::MaterialType;
    let mut m = EditModel::new();
    let mat = m
        .add_material(MaterialProp {
            id: MaterialId(0),
            name: "Timber TC13 / C24".into(),
            kind: MaterialType::User,
            standard: "GB 50005".into(),
            grade: "TC13".into(),
            e: 10_000e6,
            nu: 0.3,
            g: 10_000e6 / 2.6,
            density: 450.0,
            alpha: 5e-6,
            strength: 0.0,
            time_dependent: None,
        })
        .unwrap();
    let col_sec = m
        .add_section(
            "200x200",
            SectionShape::User(UserShape::SolidRect { b: 0.200, h: 0.200 }),
        )
        .unwrap();
    let beam_sec = m
        .add_section(
            "150x300",
            SectionShape::User(UserShape::SolidRect { b: 0.150, h: 0.300 }),
        )
        .unwrap();
    let (bay, storey, ns) = (4.0, 3.0, 2usize);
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
    m.set_active_case(LoadCaseId(0)).unwrap();
    for &id in &beams {
        m.set_member_uniform_load(id, MemberUniformLoad3D::new(0.0, 0.0, -1.5e3))
            .unwrap();
    }
    m.set_active_case(ll).unwrap();
    for &id in &beams {
        m.set_member_uniform_load(id, MemberUniformLoad3D::new(0.0, 0.0, -2e3))
            .unwrap();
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
    let uls = mk(&mut m, "ULS", &[(LoadCaseId(0), 1.3), (ll, 1.5)]);
    let sls = mk(&mut m, "SLS", &[(LoadCaseId(0), 1.0), (ll, 1.0)]);
    m.edit_loads(|l| {
        l.timber.combos_uls = vec![uls];
        l.timber.combos_sls = vec![sls];
        // EC5 grade override so switching code works on the same model.
        l.timber.grades.push(TimberGradeOverride {
            material: mat.0,
            grade: String::new(),
            ..Default::default()
        });
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "timber_design_tests.rs"]
mod tests;
