//! Civil NX *Design › Steel Design* to GB 50017-2017 (legacy-rewrite
//! round 1, 2026-12; the legacy-main implementation was reference only).
//!
//! [`SteelDesignData`] (saved in `LoadsData::steel`) holds the editable
//! code coefficients, the design combinations (ULS / SLS roles), per-
//! material grade overrides and per-member design parameters (effective
//! length factors / lengths, buckling curves, class override, βb, …).
//! [`run`] collects member forces at i / mid / j from every ULS
//! combination (max and min sides), runs
//! [`design_codes::gb50017::check_member`] and keeps, per member and
//! check kind, the governing row.  Deflection uses the SLS combinations
//! (Hermite mid-point displacement relative to the chord).
//!
//! Axis mapping: GB x = strong axis = member local y bending
//! (`Mx = My`, `Ix = Iy`), GB y = weak axis (`My = Mz`, `Iy = Iz`),
//! web-plane shear `V = Vz`.  Midspan moments are reconstructed from
//! the end forces assuming uniform transverse load (exact for uniform
//! load, approximate otherwise — same assumption as the diagram sampler).

use std::collections::HashMap;

use design_codes::gb50017::{
    self as gb, BucklingCurve, CheckKind, Coefficients, Forces, MemberParams, PlateDims,
    SectionClass, SectionProps, ShapeKind,
};
use design_codes::materials::MaterialType;
use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::edit_model::{EditMember, EditModel};
use crate::properties::{DbFamily, SectionShape, UserShape};
use nx_i18n::trf;

// ── Coefficient mirror (serde) ───────────────────────────────────────────

macro_rules! coeff_mirror {
    ([$($f:ident),* $(,)?]) => {
        /// Serde mirror of [`Coefficients`] (code defaults).
        #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
        #[serde(default)]
        pub struct SteelCoeffMirror { $(pub $f: f64,)* }
        impl Default for SteelCoeffMirror {
            fn default() -> Self { Self::from(Coefficients::default()) }
        }
        impl From<Coefficients> for SteelCoeffMirror {
            fn from(c: Coefficients) -> Self { Self { $($f: c.$f,)* } }
        }
        impl SteelCoeffMirror {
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
    gamma_x_i,
    gamma_y_i,
    gamma_box,
    gamma_other,
    phi_b_corr_a,
    phi_b_corr_b,
    phi_b_approx_den,
    box_exempt_h_b0,
    box_exempt_l1_b0,
    eta_closed,
    nex_factor,
    net_fracture,
    lambda_allow_comp,
    lambda_allow_tens,
    defl_limit_den,
    beta_b_default,
    beta_m_default,
]);

// ── Input data ───────────────────────────────────────────────────────────

/// Per-material grade override.  `f` / `fv` / `fy` of 0 = Table 4.4.1
/// value for the governing plate thickness.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GradeOverride {
    /// Model material id.
    pub material: u32,
    /// GB 50017 grade name (Q235…Q460); empty = from the material.
    pub grade: String,
    pub f: f64,
    pub fv: f64,
    pub fy: f64,
}

impl Default for GradeOverride {
    fn default() -> Self {
        Self {
            material: 0,
            grade: String::new(),
            f: 0.0,
            fv: 0.0,
            fy: 0.0,
        }
    }
}

/// Per-member design parameters (only members that differ from the
/// defaults need an entry).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MemberDesignParam {
    pub member: u32,
    /// Effective length factors (in-plane / out-of-plane).
    pub kx: f64,
    pub ky: f64,
    /// Explicit effective lengths (m); 0 = K × member length.
    pub l0x: f64,
    pub l0y: f64,
    /// Lateral support spacing l1 (m); 0 = member length.
    pub l1: f64,
    /// Buckling curves: −1 auto, 0 a, 1 b, 2 c, 3 d.
    pub curve_x: i8,
    pub curve_y: i8,
    /// Section class override: 0 auto, 1–5 = S1–S5.
    pub class_override: u8,
    /// βb override; 0 = coefficient default.
    pub beta_b: f64,
    /// βmx/βtx override; 0 = from end moments.
    pub beta_m: f64,
    /// Compression flange laterally restrained (§6.2.1).
    pub flange_restrained: bool,
    /// Hot-rolled section (curve selection); welded otherwise.
    pub rolled: bool,
    /// Welded flange with flame-cut edges (curve selection).
    pub flame_cut: bool,
    /// Member type: 0 main, 1 other / support (slenderness limit).
    pub member_type: u8,
    /// Net/gross area ratio An/A (holes); 1 = no holes.
    pub net_ratio: f64,
    /// Exclude this member from steel design.
    pub exclude: bool,
}

impl Default for MemberDesignParam {
    fn default() -> Self {
        Self {
            member: 0,
            kx: 1.0,
            ky: 1.0,
            l0x: 0.0,
            l0y: 0.0,
            l1: 0.0,
            curve_x: -1,
            curve_y: -1,
            class_override: 0,
            beta_b: 0.0,
            beta_m: 0.0,
            flange_restrained: false,
            rolled: false,
            flame_cut: false,
            member_type: 0,
            net_ratio: 1.0,
            exclude: false,
        }
    }
}

impl MemberDesignParam {
    pub fn is_default(&self) -> bool {
        *self
            == Self {
                member: self.member,
                ..Self::default()
            }
    }
}

/// Steel design input (GB 50017-2017).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SteelDesignData {
    pub coeff: SteelCoeffMirror,
    /// ULS combination ids; empty = all combinations.
    pub combos_uls: Vec<u32>,
    /// SLS combination ids (deflection); empty = none.
    pub combos_sls: Vec<u32>,
    pub grades: Vec<GradeOverride>,
    pub members: Vec<MemberDesignParam>,
    /// Default K for members without an entry.
    pub default_kx: f64,
    pub default_ky: f64,
}

impl Default for SteelDesignData {
    fn default() -> Self {
        Self {
            coeff: SteelCoeffMirror::default(),
            combos_uls: Vec::new(),
            combos_sls: Vec::new(),
            grades: Vec::new(),
            members: Vec::new(),
            default_kx: 1.0,
            default_ky: 1.0,
        }
    }
}

impl SteelDesignData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn param_for(&self, member: u32) -> MemberDesignParam {
        self.members
            .iter()
            .find(|p| p.member == member)
            .cloned()
            .unwrap_or(MemberDesignParam {
                member,
                kx: self.default_kx,
                ky: self.default_ky,
                ..Default::default()
            })
    }
    pub fn grade_override(&self, material: u32) -> Option<&GradeOverride> {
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

/// GB section properties (mm) of a model member, or `None` when the
/// member has no usable section values.
pub fn section_props(model: &EditModel, m: &EditMember) -> Option<(SectionProps, bool)> {
    // (props, rolled-by-default)
    let sp = m.section_id.and_then(|id| model.section_prop(id));
    let (kind, dims, rolled) = match sp.map(|s| &s.shape) {
        Some(SectionShape::User(u)) => {
            let (kind, dims) = match *u {
                UserShape::I { h, b, tw, tf } => (ShapeKind::I, PlateDims { h, b, tw, tf }),
                UserShape::Box { b, h, tw, tf } => (ShapeKind::Box, PlateDims { h, b, tw, tf }),
                UserShape::Channel { h, b, tw, tf } => {
                    (ShapeKind::Channel, PlateDims { h, b, tw, tf })
                }
                UserShape::Angle { h, b, t } => {
                    (ShapeKind::Angle, PlateDims { h, b, tw: t, tf: t })
                }
                UserShape::Tee { h, b, tw, tf } => (ShapeKind::Tee, PlateDims { h, b, tw, tf }),
                UserShape::Pipe { d, t } => (
                    ShapeKind::Pipe,
                    PlateDims {
                        h: d,
                        b: d,
                        tw: t,
                        tf: t,
                    },
                ),
                UserShape::SolidRect { b, h } => (
                    ShapeKind::SolidRect,
                    PlateDims {
                        h,
                        b,
                        tw: 0.0,
                        tf: 0.0,
                    },
                ),
                UserShape::SolidCircle { d } => (
                    ShapeKind::SolidCircle,
                    PlateDims {
                        h: d,
                        b: d,
                        tw: 0.0,
                        tf: 0.0,
                    },
                ),
            };
            (kind, dims, false)
        }
        Some(SectionShape::Db {
            family,
            designation,
        }) => {
            use section_properties::section_library::steel::{
                AngleSection, ChannelSection, ISection,
            };
            let d = designation.as_str();
            match family {
                DbFamily::EnI | DbFamily::UkI | DbFamily::GbI | DbFamily::GbH => {
                    let s = ISection::from_designation(d)?;
                    (
                        ShapeKind::I,
                        PlateDims {
                            h: s.height,
                            b: s.flange_width,
                            tw: s.web_thickness,
                            tf: s.flange_thickness,
                        },
                        true,
                    )
                }
                DbFamily::EnChannel | DbFamily::GbChannel => {
                    let s = ChannelSection::from_designation(d)?;
                    (
                        ShapeKind::Channel,
                        PlateDims {
                            h: s.height,
                            b: s.flange_width,
                            tw: s.web_thickness,
                            tf: s.flange_thickness,
                        },
                        true,
                    )
                }
                DbFamily::Angle | DbFamily::GbAngle => {
                    let s = AngleSection::from_designation(d)?;
                    (
                        ShapeKind::Angle,
                        PlateDims {
                            h: s.leg_a,
                            b: s.leg_b,
                            tw: s.thickness,
                            tf: s.thickness,
                        },
                        true,
                    )
                }
            }
        }
        Some(SectionShape::Tapered { i, .. }) => {
            // Design on the i-end shape (partial; tapered steel members
            // are not specially treated by GB 50017 in this round).
            let mut probe = m.clone();
            probe.section_id = None;
            let _ = probe;
            match &**i {
                SectionShape::User(UserShape::I { h, b, tw, tf }) => (
                    ShapeKind::I,
                    PlateDims {
                        h: *h,
                        b: *b,
                        tw: *tw,
                        tf: *tf,
                    },
                    false,
                ),
                _ => (ShapeKind::Other, PlateDims::default(), false),
            }
        }
        _ => (ShapeKind::Other, PlateDims::default(), false),
    };
    let v = sp.map(|s| s.values);
    let (area, iy, iz, depth, width) = match v {
        Some(v) => (v.area, v.iy, v.iz, v.depth, v.width),
        None => {
            let s = m.section;
            (s.area(), s.iy(), s.iz(), 0.0, 0.0)
        }
    };
    if area <= 0.0 || iy <= 0.0 || iz <= 0.0 {
        return None;
    }
    let mut dims = dims;
    if dims.h <= 0.0 {
        dims.h = depth;
    }
    if dims.b <= 0.0 {
        dims.b = width;
    }
    // mm conversion.
    let mm = 1e3;
    let a = area * 1e6;
    let ix = iy * 1e12; // GB strong = member Iy
    let iy_gb = iz * 1e12;
    let wx = if dims.h > 0.0 {
        ix / (dims.h * mm / 2.0)
    } else {
        0.0
    };
    let wy = if dims.b > 0.0 {
        iy_gb / (dims.b * mm / 2.0)
    } else {
        0.0
    };
    // First moment at the neutral axis for I/box/channel/tee from plate
    // geometry (mm³); 0 = unknown (shear approximation in design-codes).
    let (h, b, tw, tf) = (dims.h * mm, dims.b * mm, dims.tw * mm, dims.tf * mm);
    let s_na = match kind {
        ShapeKind::I | ShapeKind::Channel | ShapeKind::Tee if h > 0.0 && tw > 0.0 => {
            b * tf * (h / 2.0 - tf / 2.0) + tw * (h / 2.0 - tf).powi(2) / 2.0
        }
        ShapeKind::Box if h > 0.0 && tw > 0.0 => {
            // Flange first moment + both webs above the neutral axis.
            b * tf * (h / 2.0 - tf / 2.0) + tw * (h / 2.0 - tf).powi(2)
        }
        _ => 0.0,
    };
    Some((
        SectionProps {
            kind,
            dims: PlateDims { h, b, tw, tf },
            a,
            a_net: a,
            ix,
            iy: iy_gb,
            wx1: wx,
            wx2: wx,
            wy,
            s_na,
            j: 0.0,
        },
        rolled,
    ))
}

/// Resolved design values of one member's material.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedGrade {
    pub grade_name: String,
    pub f: f64,
    pub fv: f64,
    pub fy: f64,
    pub fu: f64,
    pub eps_k: f64,
    pub status: design_codes::time_dependent::VerificationStatus,
}

/// Resolve the GB grade of a member: override → material grade →
/// nearest grade by fy.  `None` for non-steel materials.
pub fn resolve_grade(
    model: &EditModel,
    data: &SteelDesignData,
    m: &EditMember,
    t_mm: f64,
) -> Option<ResolvedGrade> {
    let mat = m.material.and_then(|id| model.material(id));
    let ov = m.material.and_then(|id| data.grade_override(id.0));
    let name = ov
        .map(|o| o.grade.clone())
        .filter(|g| !g.is_empty())
        .or_else(|| mat.map(|x| x.grade.clone()))
        .unwrap_or_default();
    let grade = gb::grade(&name).or_else(|| {
        // Nearest grade by characteristic strength for steel materials.
        let fy = mat.map(|x| x.strength / 1e6).unwrap_or(0.0);
        if mat.is_some_and(|x| x.kind == MaterialType::Steel) && fy > 0.0 {
            gb::GRADES.iter().min_by(|a, b| {
                (a.fy_nominal - fy)
                    .abs()
                    .total_cmp(&(b.fy_nominal - fy).abs())
            })
        } else {
            None
        }
    })?;
    let band = grade.band(if t_mm > 0.0 { t_mm } else { 16.0 });
    let (mut f, mut fv, mut fy) = (band.f, band.fv, band.fy);
    if let Some(o) = ov {
        if o.f > 0.0 {
            f = o.f;
        }
        if o.fv > 0.0 {
            fv = o.fv;
        }
        if o.fy > 0.0 {
            fy = o.fy;
        }
    }
    Some(ResolvedGrade {
        grade_name: grade.name.to_string(),
        f,
        fv,
        fy,
        fu: grade.fu,
        eps_k: grade.eps_k(),
        status: grade.status,
    })
}

// ── Force extraction ─────────────────────────────────────────────────────

/// Section forces at i / mid / j in GB convention (N tension +, Mx/My
/// N·mm, V N).  Midspan from uniform-load reconstruction.
fn member_forces(r: &FrameAnalysisResult3D, mi: usize, len_m: f64) -> [Forces; 3] {
    let g = r.member_end_forces[mi];
    // Section forces: i end (sagging +), j end.
    let n = -g[0]; // tension +
    let (vy_i, vz_i, my_i, mz_i) = (g[1], g[2], -g[4], -g[5]);
    let (vy_j, vz_j, my_j, mz_j) = (-g[7], -g[8], g[10], g[11]);
    let mid = |mi_: f64, vi: f64, vj: f64| {
        // dM/dx = V, V linear (uniform load): M_mid = M_i + (3Vi+Vj)L/8…
        // with V(x) = Vi + (Vj−Vi)x/L: M(L/2) = Mi + Vi·L/2 + (Vj−Vi)L/8.
        mi_ + vi * len_m / 2.0 + (vj - vi) * len_m / 8.0
    };
    let mk = |mx: f64, my: f64, v: f64| Forces {
        n,
        mx: mx * 1e3,
        my: my * 1e3,
        v,
    };
    [
        mk(my_i, mz_i, vz_i),
        mk(
            mid(my_i, vz_i, vz_j),
            mid(mz_i, -vy_i, -vy_j),
            (vz_i + vz_j) / 2.0,
        ),
        mk(my_j, mz_j, vz_j),
    ]
}

/// Chord-relative mid-point deflection ratio |δ|/L (Hermite), transverse
/// components in member local y/z.
fn deflection_ratio(r: &FrameAnalysisResult3D, mi: usize, len_m: f64) -> Option<f64> {
    let (ni, nj) = *r.member_nodes.get(mi)?;
    let (x, y, z) = r.member_local_axes(mi).ok()?;
    let _ = x;
    let u = |node: usize| -> [f64; 6] {
        let mut a = [0.0; 6];
        a.copy_from_slice(&r.displacements[node * 6..node * 6 + 6]);
        a
    };
    let (ui, uj) = (u(ni), u(nj));
    let dot = |a: [f64; 3], v: [f64; 3]| a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
    // Local transverse displacement and rotation at each end.
    // Bending in x–z plane: w = u·ẑ, slope dw/dx = −θ·ŷ.
    // Bending in x–y plane: v = u·ŷ, slope dv/dx = θ·ẑ.
    let (wi, wj) = (dot([ui[0], ui[1], ui[2]], z), dot([uj[0], uj[1], uj[2]], z));
    let (vi, vj) = (dot([ui[0], ui[1], ui[2]], y), dot([uj[0], uj[1], uj[2]], y));
    let (swi, swj) = (
        -dot([ui[3], ui[4], ui[5]], y),
        -dot([uj[3], uj[4], uj[5]], y),
    );
    let (svi, svj) = (dot([ui[3], ui[4], ui[5]], z), dot([uj[3], uj[4], uj[5]], z));
    let mid = |a: f64, b: f64, sa: f64, sb: f64| {
        // Hermite mid value minus chord mid value.
        (a + b) / 2.0 + len_m * (sa - sb) / 8.0 - (a + b) / 2.0
    };
    let dw = mid(wi, wj, swi, swj).abs();
    let dv = mid(vi, vj, svi, svj).abs();
    Some(dw.max(dv) / len_m)
}

// ── Results ──────────────────────────────────────────────────────────────

/// One governing row: member × check kind.
#[derive(Debug, Clone, PartialEq)]
pub struct SteelRow {
    pub member: u32,
    pub kind: CheckKind,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    /// Design position: 0 i, 1 mid, 2 j.
    pub position: u8,
    pub detail: Vec<(&'static str, f64)>,
}

impl SteelRow {
    pub fn ok(&self) -> bool {
        self.ratio <= 1.0
    }
}

/// Per-member summary.
#[derive(Debug, Clone, PartialEq)]
pub struct SteelMemberSummary {
    pub member: u32,
    pub grade: String,
    pub class: SectionClass,
    pub governing: Option<CheckKind>,
    pub ratio: f64,
    pub combo: String,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct SteelResults {
    pub rows: Vec<SteelRow>,
    pub members: Vec<SteelMemberSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl SteelResults {
    pub fn n_ng(&self) -> usize {
        self.members.iter().filter(|m| m.ratio > 1.0).count()
    }
    /// Governing ratio per member (viewport colour map).
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.members.iter().map(|m| (m.member, m.ratio)).collect()
    }
    /// Governing ratio per member within one check group.
    pub fn member_ratios_for(&self, group: Option<u8>) -> HashMap<u32, f64> {
        let mut out: HashMap<u32, f64> = HashMap::new();
        for r in &self.rows {
            if group.is_none_or(|g| r.kind.group() == g) {
                let e = out.entry(r.member).or_insert(0.0);
                *e = e.max(r.ratio);
            }
        }
        out
    }
    pub fn report_markdown(&self, data: &SteelDesignData) -> String {
        let mut s = String::new();
        s.push_str("# Steel design check — GB 50017-2017\n\n");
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
            let (check, clause) = m
                .governing
                .map(|k| (k.label(), k.clause()))
                .unwrap_or(("—", "—"));
            s.push_str(&format!(
                "| {} | {} | {} | {} | {} | {:.3} | {} | {} |\n",
                m.member,
                m.grade,
                m.class.label(),
                check,
                clause,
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
                "| {} | {} | {} | {:.2} | {:.2} | {:.3} | {} | {} |\n",
                r.member,
                r.kind.label(),
                r.kind.clause(),
                r.demand,
                r.capacity,
                r.ratio,
                r.combo,
                ["i", "mid", "j"][r.position as usize]
            ));
        }
        if !self.warnings.is_empty() {
            s.push_str("\n## Warnings\n\n");
            for w in &self.warnings {
                s.push_str(&format!("- {w}\n"));
            }
        }
        let _ = data;
        s.push_str(
            "\nNotes: S5 effective-section/post-buckling strength (§7.3/§6.4/§8.4), \
             torsional equivalent slenderness (§7.2.2), fatigue and connections are not \
             modelled in this round. Table bodies marked partial in the GUI should be \
             re-checked against the printed standard.\n",
        );
        s
    }
}

/// Run the steel design check.
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<SteelResults, String> {
    let data = &model.loads().steel;
    data.validate()?;
    let coeff = data.coeff.to_crate();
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
    let mut out = SteelResults::default();
    for (mi, m) in model.members().iter().enumerate() {
        let par_in = data.param_for(m.id.0);
        if par_in.exclude {
            out.n_skipped += 1;
            continue;
        }
        let Some((mut sec, rolled_default)) = section_props(model, m) else {
            out.n_skipped += 1;
            continue;
        };
        let Some(gr) = resolve_grade(model, data, m, sec.dims.t_max()) else {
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
        let (auto_cx, auto_cy) = gb::default_curves(
            sec.kind,
            par_in.rolled || rolled_default,
            par_in.flame_cut,
            if sec.dims.h > 0.0 {
                sec.dims.b / sec.dims.h
            } else {
                0.0
            },
            sec.dims.t_max(),
            &gr.grade_name,
        );
        let curve = |v: i8, auto: BucklingCurve| {
            if v < 0 {
                auto
            } else {
                BucklingCurve::from_u8(v as u8).unwrap_or(auto)
            }
        };
        // βmx/βtx from the governing combo's end moments, per combo below.
        let mut best: HashMap<CheckKind, SteelRow> = HashMap::new();
        let mut member_warnings: Vec<String> = Vec::new();
        let mut class_seen = SectionClass::S1;
        let consider = |res: &gb::MemberResult,
                        combo: &str,
                        pos: u8,
                        best: &mut HashMap<CheckKind, SteelRow>| {
            for c in &res.checks {
                let row = SteelRow {
                    member: m.id.0,
                    kind: c.kind,
                    ratio: c.ratio,
                    demand: c.demand,
                    capacity: c.capacity,
                    combo: combo.to_string(),
                    position: pos,
                    detail: c.detail.clone(),
                };
                match best.get(&c.kind) {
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
                let beta_m = if par_in.beta_m > 0.0 {
                    par_in.beta_m
                } else {
                    gb::beta_from_end_moments(forces[0].mx, forces[2].mx)
                };
                let beta_my = if par_in.beta_m > 0.0 {
                    par_in.beta_m
                } else {
                    gb::beta_from_end_moments(forces[0].my, forces[2].my)
                };
                let par = MemberParams {
                    l0x: if par_in.l0x > 0.0 {
                        par_in.l0x * 1e3
                    } else {
                        par_in.kx * len_mm
                    },
                    l0y: if par_in.l0y > 0.0 {
                        par_in.l0y * 1e3
                    } else {
                        par_in.ky * len_mm
                    },
                    l1: if par_in.l1 > 0.0 {
                        par_in.l1 * 1e3
                    } else {
                        len_mm
                    },
                    curve_x: curve(par_in.curve_x, auto_cx),
                    curve_y: curve(par_in.curve_y, auto_cy),
                    beta_mx: beta_m,
                    beta_tx: beta_m,
                    beta_my,
                    beta_ty: beta_my,
                    beta_b: if par_in.beta_b > 0.0 {
                        par_in.beta_b
                    } else {
                        coeff.beta_b_default
                    },
                    class_override: SectionClass::from_u8(par_in.class_override),
                    flange_restrained: par_in.flange_restrained,
                    member_type: par_in.member_type,
                };
                for (pos, fc) in forces.iter().enumerate() {
                    let res = gb::check_member(
                        &sec, &par, fc, gr.f, gr.fv, gr.fy, gr.fu, gr.eps_k, None, &coeff,
                    );
                    class_seen = class_seen.max(res.class);
                    for w in &res.warnings {
                        let w = w.to_string();
                        if !member_warnings.contains(&w) {
                            member_warnings.push(w);
                        }
                    }
                    consider(&res, &label, pos as u8, &mut best);
                }
            }
        }
        // Deflection from SLS combinations.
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
                    let row = SteelRow {
                        member: m.id.0,
                        kind: CheckKind::Deflection,
                        ratio: dr * coeff.defl_limit_den,
                        demand: dr,
                        capacity: 1.0 / coeff.defl_limit_den,
                        combo: label,
                        position: 1,
                        detail: vec![("|δ|/L", dr), ("L/n", coeff.defl_limit_den)],
                    };
                    match best.get(&CheckKind::Deflection) {
                        Some(old) if old.ratio >= row.ratio => {}
                        _ => {
                            best.insert(CheckKind::Deflection, row);
                        }
                    }
                }
            }
        }
        let mut rows: Vec<SteelRow> = CheckKind::ALL
            .iter()
            .filter_map(|k| best.remove(k))
            .collect();
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.members.push(SteelMemberSummary {
            member: m.id.0,
            grade: gr.grade_name.clone(),
            class: class_seen,
            governing: governing.as_ref().map(|g| g.kind),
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
    Ok(out)
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Steel frame demo: 2 bays × 3 storeys, Q345 H columns / I beams,
/// DL / LL / Wind cases and ULS/SLS design combinations.
pub fn steel_demo_frame() -> EditModel {
    use crate::edit_model::{LoadCaseId, MemberId, NodeId, SupportSpec};
    use crate::properties::{MATERIAL_DB, MaterialId, MaterialProp};
    let mut m = EditModel::new();
    let row = MATERIAL_DB
        .iter()
        .find(|r| r.standard == "GB 50017-2017" && r.grade == "Q345")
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
            "I500x200x10x16",
            SectionShape::User(UserShape::I {
                h: 0.500,
                b: 0.200,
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
            // Split beams at midspan for deflection / midspan moments.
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
    // Load cases: DL (0, self weight + floor), LL, Wind.
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    let ll = m.add_load_case("LL").unwrap();
    let wind = m.add_load_case("Wind").unwrap();
    use crate::edit_model::MemberUniformLoad3D;
    m.set_active_case(LoadCaseId(0)).unwrap();
    for &id in &beams {
        // Uniform load along member local z (downward; local z is up).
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
    // Design combinations (GB 50068-style factors, editable in the GUI):
    // ULS1 = 1.3DL + 1.5LL, ULS2 = 1.3DL + 1.5Wind + 0.9LL, SLS = DL + LL.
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
    let uls1 = mk(&mut m, "ULS1", &[(LoadCaseId(0), 1.3), (ll, 1.5)]);
    let uls2 = mk(
        &mut m,
        "ULS2",
        &[(LoadCaseId(0), 1.3), (wind, 1.5), (ll, 0.9)],
    );
    let sls = mk(&mut m, "SLS", &[(LoadCaseId(0), 1.0), (ll, 1.0)]);
    m.edit_loads(|l| {
        l.steel.combos_uls = vec![uls1, uls2];
        l.steel.combos_sls = vec![sls];
        // Columns: in-plane K = 1.2 (sway frame), out-of-plane l0 = storey.
        for &id in &columns {
            l.steel.members.push(MemberDesignParam {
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
#[path = "steel_design_tests.rs"]
mod tests;
