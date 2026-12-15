//! Building design round 4, phase 1 (core + model layer, 2026-12):
//! SRC （型钢混凝土， JGJ 138 style), plate/shell/wall RC
//! (Wood–Armer + punching), frame column effective-length K
//! (GB 50010 §6.2.20 style) and the data wiring for biaxial
//! eccentric compression (§6.2.21, checked in
//! [`crate::concrete_design`]).
//!
//! [`BuildingDesignData`] (saved in `LoadsData::building`) holds the
//! editable coefficients of the three design-codes modules
//! (`src_design` / `plate_rc` / `frame_length`, every value partial),
//! the design combinations, per-member SRC assignments, per-plate RC
//! parameters, wall strips, punching columns and the frame-K
//! settings.  [`run`] collects member forces (i/mid/j, like the RC
//! round) and shell resultants (centroid + nodes, per combination)
//! and keeps governing rows per element × check kind.
//!
//! Shell sign conversion: shell Mx/My are top-face-tension positive
//! (N·m/m); plate design uses sagging-positive N·mm/mm, so
//! `m = −Mx` numerically.  Membrane Nx/Ny are tension-positive
//! N/m → N/mm by /1000.
//!
//! Undo: the data lives in `LoadsData`, so GUI edits through
//! `EditModel::edit_loads` are one snapshot undo step, like every
//! other design round.  Persistence: serde defaults, default data
//! is skipped in the project file, old files open unchanged.

use std::collections::HashMap;

use design_codes::frame_length::{self, KResult};
use design_codes::gb50010 as gb;
use design_codes::materials::MaterialType;
use design_codes::plate_rc::{self, ColumnPosition};
use design_codes::src_design::{self, CheckKind as SrcCheckKind};
use nx_i18n::trf;
use serde::{Deserialize, Serialize};
use structural_analysis::FrameAnalysisResult3D;

use crate::app_state::AnalysisResult;
use crate::concrete_design::{self, MemberDesignParam};
use crate::edit_model::{EditMember, EditModel, MemberId, NodeId};
use crate::plate::EditPlate;

// ── Coefficient mirrors (serde) ──────────────────────────────────────────

macro_rules! coeff_mirror {
    ($name:ident, $ty:ty, [$($f:ident),* $(,)?]) => {
        /// Serde mirror of the design-codes coefficient struct
        /// (code defaults, all partial).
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
            /// `(key, value)` mutable access for the GUI grid.
            pub fn fields_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
                vec![$((stringify!($f), &mut self.$f),)*]
            }
            pub fn is_default(&self) -> bool {
                *self == Self::default()
            }
        }
    };
}

coeff_mirror!(
    SrcCoeffMirror,
    src_design::Coefficients,
    [
        gamma0,
        eps_cu_base,
        eps_cu_slope,
        ea_min_mm,
        ea_div,
        cm_a,
        cm_b,
        eta_ns_den,
        zeta_c_k,
        axial_comp_factor,
        shear_conc_k,
        shear_conc_cap,
        shear_web_k,
        shear_n_comp,
        shear_n_tens,
        shear_n_cap_k,
        shear_lambda_min,
        shear_lambda_max,
        shear_section_k,
        shear_section_web_k,
        axial_ratio_steel_k,
        axial_ratio_lim_g0,
        axial_ratio_lim_g1,
        axial_ratio_lim_g2,
        axial_ratio_lim_g3,
        axial_ratio_lim_g4,
        rho_a_min,
        rho_a_max,
        rho_s_min,
        rho_s_max,
        rho_sv_min_k,
        cover_shape_min,
        cover_min,
        lambda_limit_l0b,
    ]
);

coeff_mirror!(
    PlateCoeffMirror,
    plate_rc::Coefficients,
    [
        gamma0,
        rho_min,
        rho_min_k,
        rho_max,
        membrane_k,
        crack_alpha,
        crack_cs_k,
        crack_deq_k,
        crack_lever_k,
        w_lim,
        punching_k,
        punching_eta1_a,
        punching_eta1_b,
        punching_eta2_a,
        punching_eta2_b,
        punching_alpha_interior,
        punching_alpha_edge,
        punching_alpha_corner,
        punching_beta_h_800,
        punching_beta_h_2000,
        punching_stirrup_k,
        punching_section_k,
        punching_moment_k,
        wall_axial_factor,
    ]
);

coeff_mirror!(
    FrameCoeffMirror,
    frame_length::Coefficients,
    [
        beam_factor_braced,
        beam_factor_unbraced,
        beam_factor_pinned,
        column_i_factor,
        beam_i_factor,
        alpha_fixed,
        k_max,
        k_min,
    ]
);

// ── Input data ───────────────────────────────────────────────────────────

/// Per-member SRC assignment (only assigned members are checked as
/// SRC).  Zero numeric fields inherit the model defaults.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SrcMemberParam {
    pub member: u32,
    pub exclude: bool,
    /// Concrete section override (m); 0 = from the model section.
    pub sec_b: f64,
    pub sec_h: f64,
    /// Steel shape dimensions (mm): depth, flange width, web and
    /// flange thickness; centroid offset from section centroid (mm,
    /// + toward bottom).
    pub shape_h: f64,
    pub shape_b: f64,
    pub shape_tw: f64,
    pub shape_tf: f64,
    pub shape_offset: f64,
    /// Longitudinal rebar As bottom / top (mm²); 0 = default ratio.
    pub as_bot: f64,
    pub as_top: f64,
    /// Stirrup Av/s (mm²/mm); 0 = from dia/legs/spacing.
    pub av_s: f64,
    pub stirrup_dia: f64,
    pub stirrup_legs: u32,
    pub stirrup_spacing: f64,
    /// Cover to stirrup outside (mm); 0 = model default.
    pub cover: f64,
    pub bar_dia: f64,
    /// Rebar centroid to face a_s (mm); 0 = cover+stirrup+dia/2.
    pub a_s: f64,
    /// Grade overrides; empty = model default.  Concrete grade comes
    /// from the member material / RC grade overrides.
    pub rebar: String,
    pub stirrup_grade: String,
    pub steel_grade: String,
    /// Steel shape design strength fa override (MPa); 0 = grade band.
    pub fa: f64,
    /// Effective-length source: 0 = manual kx/ky, 1 = frame K from
    /// connectivity, 2 = explicit l0x/l0y.
    pub k_source: u8,
    pub kx: f64,
    pub ky: f64,
    /// Explicit effective lengths (m); used when k_source = 2
    /// (0 = K × length).
    pub l0x: f64,
    pub l0y: f64,
    /// Braced (no sway) for frame K: −1 inherit, 0 unbraced, 1 braced.
    pub braced: i8,
    /// Seismic grade 1..4 for the axial-ratio limit; 0 = inherit.
    pub seismic_grade: u8,
    /// Design mode: −1 inherit, 0 check, 1 design required rebar.
    pub design_mode: i8,
    pub symmetric: i8,
}

impl Default for SrcMemberParam {
    fn default() -> Self {
        Self {
            member: 0,
            exclude: false,
            sec_b: 0.0,
            sec_h: 0.0,
            shape_h: 400.0,
            shape_b: 300.0,
            shape_tw: 12.0,
            shape_tf: 20.0,
            shape_offset: 0.0,
            as_bot: 0.0,
            as_top: 0.0,
            av_s: 0.0,
            stirrup_dia: 0.0,
            stirrup_legs: 0,
            stirrup_spacing: 0.0,
            cover: 0.0,
            bar_dia: 0.0,
            a_s: 0.0,
            rebar: String::new(),
            stirrup_grade: String::new(),
            steel_grade: String::new(),
            fa: 0.0,
            k_source: 0,
            kx: 1.0,
            ky: 1.0,
            l0x: 0.0,
            l0y: 0.0,
            braced: -1,
            seismic_grade: 0,
            design_mode: -1,
            symmetric: -1,
        }
    }
}

/// Per-plate RC parameters.  Plates without an entry are checked
/// with the model defaults when their material is concrete.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PlateDesignParam {
    pub plate: u32,
    pub exclude: bool,
    /// Thickness override (mm); 0 = plate thickness.
    pub thickness: f64,
    /// Concrete grade override; empty = plate material / default.
    pub concrete_grade: String,
    pub rebar: String,
    /// Cover to bar surface (mm) bottom / top; 0 = model default.
    pub cover_bot: f64,
    pub cover_top: f64,
    pub bar_dia: f64,
    /// Provided reinforcement (mm²/m); 0 = default ratio × 1000·h.
    pub asx_bot: f64,
    pub asy_bot: f64,
    pub asx_top: f64,
    pub asy_top: f64,
}

impl Default for PlateDesignParam {
    fn default() -> Self {
        Self {
            plate: 0,
            exclude: false,
            thickness: 0.0,
            concrete_grade: String::new(),
            rebar: String::new(),
            cover_bot: 0.0,
            cover_top: 0.0,
            bar_dia: 0.0,
            asx_bot: 0.0,
            asy_bot: 0.0,
            asx_top: 0.0,
            asy_top: 0.0,
        }
    }
}

/// Wall equivalent-column-strip assignment for one plate.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WallParam {
    pub plate: u32,
    pub exclude: bool,
    /// Strip width along the wall (m).
    pub strip_width_m: f64,
    /// Effective length l0 (m); 0 = 3.0 m default.
    pub l0_m: f64,
    /// Vertical reinforcement per face (mm², whole strip);
    /// 0 = default ratio.
    pub as_face: f64,
    /// Rebar centroid to face (mm); 0 = cover + dia/2.
    pub a_s: f64,
    pub concrete_grade: String,
    pub rebar: String,
}

impl Default for WallParam {
    fn default() -> Self {
        Self {
            plate: 0,
            exclude: false,
            strip_width_m: 1.0,
            l0_m: 0.0,
            as_face: 0.0,
            a_s: 0.0,
            concrete_grade: String::new(),
            rebar: String::new(),
        }
    }
}

/// Punching-shear column at a node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PunchingParam {
    pub node: u32,
    pub exclude: bool,
    /// Column dimensions (mm).
    pub cx_mm: f64,
    pub cy_mm: f64,
    /// 0 interior, 1 edge, 2 corner.
    pub position: u8,
    /// Slab thickness (mm); 0 = mean thickness of plates at the node.
    pub thickness_mm: f64,
    /// Cover to bar centroid (mm); 0 = plate cover + bar dia/2.
    pub a_s_mm: f64,
    pub concrete_grade: String,
    /// Punching force override (kN); 0 = column axial-force jump at
    /// the node (partial estimate).
    pub fl_override_kn: f64,
    /// Unbalanced moment override (kN·m); 0 = column end-moment jump.
    pub moment_override_knm: f64,
    /// Total stirrup area crossing the critical section (mm²).
    pub asv_mm2: f64,
}

impl Default for PunchingParam {
    fn default() -> Self {
        Self {
            node: 0,
            exclude: false,
            cx_mm: 400.0,
            cy_mm: 400.0,
            position: 0,
            thickness_mm: 0.0,
            a_s_mm: 0.0,
            concrete_grade: String::new(),
            fl_override_kn: 0.0,
            moment_override_knm: 0.0,
            asv_mm2: 0.0,
        }
    }
}

/// Building-design input (SRC + plate/wall RC + punching + frame K).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BuildingDesignData {
    pub coeff_src: SrcCoeffMirror,
    pub coeff_plate: PlateCoeffMirror,
    pub coeff_frame: FrameCoeffMirror,
    /// ULS combination ids; empty = all combinations.
    pub combos_uls: Vec<u32>,
    /// Quasi-permanent combination ids (plate crack width).
    pub combos_quasi: Vec<u32>,
    pub src_members: Vec<SrcMemberParam>,
    pub plates: Vec<PlateDesignParam>,
    pub walls: Vec<WallParam>,
    pub punching: Vec<PunchingParam>,
    /// Frame-K default: true = braced (no sway), false = unbraced.
    pub frame_braced: bool,
    /// Seismic grade 1..4; 0 = inherit `loads.seismic.grade`
    /// (fallback grade 2 when that is also auto).
    pub seismic_grade: u8,
    /// Default grades.
    pub rebar: String,
    pub stirrup_grade: String,
    pub steel_grade: String,
    /// Default concrete grade for plates/walls/punching without a
    /// concrete material.
    pub concrete_grade: String,
    /// Default cover (mm, members), plate cover (mm), bar dia (mm).
    pub cover: f64,
    pub plate_cover: f64,
    pub bar_dia: f64,
    /// Default stirrup diameter (mm), legs, spacing (mm).
    pub stirrup_dia: f64,
    pub stirrup_legs: u32,
    pub stirrup_spacing: f64,
    /// Default longitudinal ratio when As is not given (SRC).
    pub default_rho: f64,
    /// Default provided plate reinforcement ratio (per face/dir).
    pub plate_default_rho: f64,
    /// Design required reinforcement instead of checking (SRC).
    pub design_mode: bool,
    pub symmetric: bool,
}

impl Default for BuildingDesignData {
    fn default() -> Self {
        Self {
            coeff_src: SrcCoeffMirror::default(),
            coeff_plate: PlateCoeffMirror::default(),
            coeff_frame: FrameCoeffMirror::default(),
            combos_uls: Vec::new(),
            combos_quasi: Vec::new(),
            src_members: Vec::new(),
            plates: Vec::new(),
            walls: Vec::new(),
            punching: Vec::new(),
            frame_braced: false,
            seismic_grade: 0,
            rebar: "HRB400".into(),
            stirrup_grade: "HPB300".into(),
            steel_grade: "Q355".into(),
            concrete_grade: "C30".into(),
            cover: 25.0,
            plate_cover: 20.0,
            bar_dia: 20.0,
            stirrup_dia: 8.0,
            stirrup_legs: 2,
            stirrup_spacing: 150.0,
            default_rho: 0.01,
            plate_default_rho: 0.0025,
            design_mode: false,
            symmetric: true,
        }
    }
}

impl BuildingDesignData {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
    pub fn src_param_for(&self, member: u32) -> Option<&SrcMemberParam> {
        self.src_members.iter().find(|p| p.member == member)
    }
    pub fn plate_param_for(&self, plate: u32) -> PlateDesignParam {
        self.plates
            .iter()
            .find(|p| p.plate == plate)
            .cloned()
            .unwrap_or(PlateDesignParam {
                plate,
                ..Default::default()
            })
    }
    /// Effective seismic grade: explicit → seismic-design data →
    /// grade 2 fallback.
    pub fn seismic_grade_of(&self, model: &EditModel) -> u8 {
        if (1..=4).contains(&self.seismic_grade) {
            self.seismic_grade
        } else if (1..=4).contains(&model.loads().seismic.grade) {
            model.loads().seismic.grade
        } else {
            2
        }
    }
    pub fn validate(&self) -> Result<(), String> {
        if self.seismic_grade > 4 {
            return Err(trf!(
                "seismic grade must be 0 (inherit) or 1..4",
                "抗震等级须为 0（继承）或 1..4"
            ));
        }
        for p in &self.src_members {
            if !(p.shape_h > 0.0
                && p.shape_b > 0.0
                && p.shape_tw > 0.0
                && p.shape_tf > 0.0
                && p.kx > 0.0
                && p.ky > 0.0
                && p.seismic_grade <= 4)
            {
                return Err(trf!(
                    "SRC member {member}: shape dimensions and K must be positive, grade 0..4",
                    "SRC 构件 {member}：型钢尺寸与 K 必须为正，抗震等级 0..4",
                    member = p.member
                ));
            }
        }
        for p in &self.punching {
            if !(p.cx_mm > 0.0 && p.cy_mm > 0.0 && p.position <= 2) {
                return Err(trf!(
                    "punching node {node}: column dimensions must be positive, position 0..2",
                    "冲切节点 {node}：柱尺寸必须为正，位置 0..2",
                    node = p.node
                ));
            }
        }
        if gb::rebar_grade(&self.rebar).is_none()
            || gb::rebar_grade(&self.stirrup_grade).is_none()
            || design_codes::gb50017::grade(&self.steel_grade).is_none()
            || gb::concrete_grade(&self.concrete_grade).is_none()
        {
            return Err(trf!(
                "unknown grade (rebar HPB300/HRB400/HRB500, steel Q235/Q355/…, concrete C15–C80)",
                "未知牌号（钢筋 HPB300/HRB400/HRB500、型钢 Q235/Q355…、混凝土 C15–C80）"
            ));
        }
        Ok(())
    }
}

// ── Frame effective-length K from connectivity ───────────────────────────

/// Frame-K result for one member, both bending planes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameKMember {
    pub member: u32,
    /// K for strong-axis bending (local x–z plane; feeds l0x).
    pub kx: f64,
    /// K for weak-axis bending (local x–y plane; feeds l0y).
    pub ky: f64,
    /// ψ = Σi_beam/Σi_column at (i, j), strong plane.
    pub psi_x: [f64; 2],
    /// ψ at (i, j), weak plane.
    pub psi_y: [f64; 2],
    /// End restraints α at (i, j), strong / weak plane.
    pub alpha_x: [f64; 2],
    pub alpha_y: [f64; 2],
    pub capped_x: bool,
    pub capped_y: bool,
    pub braced: bool,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Linear stiffness of member `o` for bending about axis `n`
/// (unit vector): i = E/L·(Iy·(n·y)² + Iz·(n·z)²).
fn i_about(model: &EditModel, o: &EditMember, n: [f64; 3]) -> f64 {
    let Ok(axes) = model.member_local_axes(o) else {
        return 0.0;
    };
    let len = model.member_length(o.id).unwrap_or(0.0);
    if len <= 0.0 {
        return 0.0;
    }
    let (cy, cz) = (dot(n, axes[1]), dot(n, axes[2]));
    o.section.E() / len * (o.section.iy() * cy * cy + o.section.iz() * cz * cz)
}

/// Compute frame K for one member from joint connectivity.
///
/// At each end, members within 30° of this member's axis count as
/// column continuation (Σi_column), the rest as beams (Σi_beam,
/// projected on the bending plane; near-end released beams are
/// skipped, far-end released beams use the pinned factor).  A
/// support restraining rotation about the plane normal makes that
/// end fixed; this member's own end release makes it pinned
/// (α = 0).  Partial: see `design_codes::frame_length`.
pub fn frame_k(model: &EditModel, member: MemberId, braced: bool) -> Option<FrameKMember> {
    let data = &model.loads().building;
    let coef = data.coeff_frame.to_crate();
    let m = model.member(member)?;
    let axes = model.member_local_axes(m).ok()?;
    let len = model.member_length(member)?;
    if len <= 0.0 {
        return None;
    }
    let plane = |normal: [f64; 3], i_this: f64, release_idx: [usize; 2]| -> KResult {
        let mut sum_beam = [0.0f64; 2];
        let mut sum_col = [i_this, i_this];
        let mut fixed = [false; 2];
        for (end, node) in [m.node_i, m.node_j].into_iter().enumerate() {
            // Support rotation restraint about the plane normal.
            if let Some(spec) = model.support(node) {
                let dofs = spec.dofs();
                fixed[end] = (0..3).all(|k| normal[k].abs() < 0.01 || dofs[3 + k].is_some())
                    && (0..3).any(|k| normal[k].abs() >= 0.01);
            }
            for o in model.members() {
                if o.id == member || (o.node_i != node && o.node_j != node) {
                    continue;
                }
                let Ok(o_axes) = model.member_local_axes(o) else {
                    continue;
                };
                let i_o = i_about(model, o, normal);
                if i_o <= 0.0 {
                    continue;
                }
                if dot(o_axes[0], axes[0]).abs() > 0.866 {
                    // Column continuation.
                    sum_col[end] += i_o;
                } else {
                    // Beam: near/far end releases about the dominant
                    // bending axis.
                    let near_i = o.node_i == node;
                    let rel = |at_i: bool| -> bool {
                        let base = if at_i { 0 } else { 3 };
                        // ry = base+1, rz = base+2.
                        if dot(normal, o_axes[1]).abs() >= dot(normal, o_axes[2]).abs() {
                            o.releases[base + 1]
                        } else {
                            o.releases[base + 2]
                        }
                    };
                    if rel(near_i) {
                        continue;
                    }
                    let mut i_beam = i_o;
                    if rel(!near_i) {
                        let main = if braced {
                            coef.beam_factor_braced
                        } else {
                            coef.beam_factor_unbraced
                        };
                        if main > 0.0 {
                            i_beam *= coef.beam_factor_pinned / main;
                        }
                    }
                    sum_beam[end] += i_beam;
                }
            }
        }
        let mut r = frame_length::k_factor(
            sum_beam[0],
            sum_beam[1],
            sum_col[0],
            sum_col[1],
            i_this,
            fixed[0],
            fixed[1],
            braced,
            &coef,
        );
        // This member's own end release → pinned end (α = 0),
        // overriding beams/support at that end.
        let mut aa = r.alpha_a;
        let mut ab = r.alpha_b;
        if m.releases[release_idx[0]] {
            aa = 0.0;
        }
        if m.releases[release_idx[1]] {
            ab = 0.0;
        }
        if aa != r.alpha_a || ab != r.alpha_b {
            let (k, capped) = frame_length::k_from_alpha(aa, ab, braced, &coef);
            r.k = k;
            r.capped = capped;
            r.alpha_a = aa;
            r.alpha_b = ab;
        }
        r
    };
    // Strong plane: bending about local y, rotation ry (release 1/4).
    let i_strong = m.section.E() * m.section.iy() / len;
    let rx = plane(axes[1], i_strong, [1, 4]);
    // Weak plane: bending about local z, rotation rz (release 2/5).
    let i_weak = m.section.E() * m.section.iz() / len;
    let ry = plane(axes[2], i_weak, [2, 5]);
    Some(FrameKMember {
        member: member.0,
        kx: rx.k,
        ky: ry.k,
        psi_x: [rx.psi_a, rx.psi_b],
        psi_y: [ry.psi_a, ry.psi_b],
        alpha_x: [rx.alpha_a, rx.alpha_b],
        alpha_y: [ry.alpha_a, ry.alpha_b],
        capped_x: rx.capped,
        capped_y: ry.capped,
        braced,
    })
}

/// Effective lengths (mm) for an SRC member from its k_source.
fn src_l0(
    model: &EditModel,
    data: &BuildingDesignData,
    p: &SrcMemberParam,
    len_m: f64,
) -> (f64, f64, Option<FrameKMember>) {
    match p.k_source {
        1 => {
            let braced = match p.braced {
                0 => false,
                1 => true,
                _ => data.frame_braced,
            };
            match frame_k(model, MemberId(p.member), braced) {
                Some(fk) => (fk.kx * len_m * 1e3, fk.ky * len_m * 1e3, Some(fk)),
                None => (p.kx * len_m * 1e3, p.ky * len_m * 1e3, None),
            }
        }
        2 => (
            if p.l0x > 0.0 {
                p.l0x * 1e3
            } else {
                p.kx * len_m * 1e3
            },
            if p.l0y > 0.0 {
                p.l0y * 1e3
            } else {
                p.ky * len_m * 1e3
            },
            None,
        ),
        _ => (p.kx * len_m * 1e3, p.ky * len_m * 1e3, None),
    }
}

// ── Material / section resolution ────────────────────────────────────────

fn plate_materials(
    model: &EditModel,
    data: &BuildingDesignData,
    grade_override: &str,
    rebar_override: &str,
    material_id: Option<u32>,
) -> Option<(plate_rc::Materials, String)> {
    let mat = material_id.and_then(|id| model.material(crate::properties::MaterialId(id)));
    let name = if !grade_override.is_empty() {
        grade_override.to_string()
    } else if let Some(m) = mat.filter(|m| m.kind == MaterialType::Concrete) {
        m.grade.clone()
    } else {
        data.concrete_grade.clone()
    };
    let grade = gb::concrete_grade(&name).or_else(|| gb::concrete_grade(&data.concrete_grade))?;
    let rebar_name = if rebar_override.is_empty() {
        &data.rebar
    } else {
        rebar_override
    };
    let rebar = gb::rebar_grade(rebar_name)?;
    let stirrup = gb::rebar_grade(&data.stirrup_grade)?;
    Some((
        plate_rc::Materials {
            fcu_k: grade.fcu_k,
            fc: grade.fc,
            ft: grade.ft,
            ftk: grade.ftk,
            ec: grade.ec,
            fy: rebar.fy,
            fy_c: rebar.fy_c,
            fyv: stirrup.fy,
            es: rebar.es,
            plain_bar: rebar.plain,
        },
        grade.name.to_string(),
    ))
}

fn plate_params(
    data: &BuildingDesignData,
    plate: &EditPlate,
    p: &PlateDesignParam,
) -> plate_rc::PlateParams {
    let thickness = if p.thickness > 0.0 {
        p.thickness
    } else {
        plate.thickness * 1e3
    };
    let cover_bot = if p.cover_bot > 0.0 {
        p.cover_bot
    } else {
        data.plate_cover
    };
    let cover_top = if p.cover_top > 0.0 {
        p.cover_top
    } else {
        data.plate_cover
    };
    let bar_dia = if p.bar_dia > 0.0 {
        p.bar_dia
    } else {
        data.bar_dia
    };
    let as_default = data.plate_default_rho * 1000.0 * thickness;
    let pick = |v: f64| if v > 0.0 { v } else { as_default };
    plate_rc::PlateParams {
        thickness,
        a_s_bot: cover_bot + bar_dia / 2.0,
        a_s_top: cover_top + bar_dia / 2.0,
        cover_bot,
        cover_top,
        bar_dia,
        asx_bot: pick(p.asx_bot),
        asy_bot: pick(p.asy_bot),
        asx_top: pick(p.asx_top),
        asy_top: pick(p.asy_top),
    }
}

/// Shell resultants → plate design forces (sagging +, N·mm/mm;
/// membrane N/mm).
fn shell_forces(r: &structural_analysis::ShellStressResultants) -> plate_rc::ShellForces {
    plate_rc::ShellForces {
        mx: -r.mx,
        my: -r.my,
        mxy: -r.mxy,
        nx: r.nx / 1000.0,
        ny: r.ny / 1000.0,
        nxy: r.nxy / 1000.0,
        qx: r.qx / 1000.0,
        qy: r.qy / 1000.0,
    }
}

// ── Results ──────────────────────────────────────────────────────────────

/// One governing SRC row: member × check kind.
#[derive(Debug, Clone, PartialEq)]
pub struct SrcRow {
    pub member: u32,
    pub kind: SrcCheckKind,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    pub position: u8,
    pub detail: Vec<(&'static str, f64)>,
}

/// Per-SRC-member summary.
#[derive(Debug, Clone, PartialEq)]
pub struct SrcSummary {
    pub member: u32,
    pub concrete: String,
    pub steel_grade: String,
    pub section: String,
    pub governing: Option<SrcCheckKind>,
    pub ratio: f64,
    pub combo: String,
    pub required: src_design::Required,
    pub design_mode: bool,
    /// Frame K used (k_source = 1), if computed.
    pub frame_k: Option<FrameKMember>,
    pub warnings: Vec<String>,
}

/// One governing plate/wall/punching row.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateRow {
    /// Plate id (0 for punching rows, which use `node`).
    pub plate: u32,
    pub node: u32,
    pub kind: plate_rc::CheckKind,
    pub ratio: f64,
    pub demand: f64,
    pub capacity: f64,
    pub combo: String,
    /// Point index: 0 centroid, 1..=4 nodes.
    pub point: u8,
    pub detail: Vec<(&'static str, f64)>,
}

/// Per-plate summary.
#[derive(Debug, Clone, PartialEq)]
pub struct PlateSummary {
    pub plate: u32,
    pub concrete: String,
    pub thickness_mm: f64,
    pub ratio: f64,
    pub governing: Option<plate_rc::CheckKind>,
    pub combo: String,
    pub required: plate_rc::Required,
}

/// Per-punching-column summary.
#[derive(Debug, Clone, PartialEq)]
pub struct PunchingSummary {
    pub node: u32,
    pub ratio: f64,
    pub combo: String,
    pub fl_kn: f64,
    pub capacity_kn: f64,
    pub um_mm: f64,
    pub eta: f64,
}

/// Building-design results.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BuildingResults {
    pub src_rows: Vec<SrcRow>,
    pub src_members: Vec<SrcSummary>,
    pub plate_rows: Vec<PlateRow>,
    pub plates: Vec<PlateSummary>,
    pub punching: Vec<PunchingSummary>,
    pub warnings: Vec<String>,
    pub n_skipped: usize,
}

impl BuildingResults {
    pub fn n_ng(&self) -> usize {
        self.src_members.iter().filter(|m| m.ratio > 1.0).count()
            + self.plates.iter().filter(|p| p.ratio > 1.0).count()
            + self.punching.iter().filter(|p| p.ratio > 1.0).count()
    }
    /// Governing ratio per SRC member (viewport colouring).
    pub fn member_ratios(&self) -> HashMap<u32, f64> {
        self.src_members
            .iter()
            .map(|m| (m.member, m.ratio))
            .collect()
    }
    /// Governing ratio per plate (viewport colouring).
    pub fn plate_ratios(&self) -> HashMap<u32, f64> {
        self.plates.iter().map(|p| (p.plate, p.ratio)).collect()
    }
    pub fn report_markdown(&self, data: &BuildingDesignData) -> String {
        let mut s = String::new();
        s.push_str("# Building design — SRC (JGJ 138 style) + plate/wall RC + punching\n\n");
        s.push_str(&format!(
            "SRC members: {} · plates: {} · punching columns: {} · NG: {} · skipped: {}\n\n",
            self.src_members.len(),
            self.plates.len(),
            self.punching.len(),
            self.n_ng(),
            self.n_skipped
        ));
        s.push_str(
            "All coefficients are **partial** (secondary sources, GUI-editable); \
             re-check against the printed JGJ 138 / GB 50010 before use.\n\n",
        );
        if !self.src_members.is_empty() {
            s.push_str("## SRC members\n\n| Member | Concrete | Steel | Section | Governing | Ratio | Combination | As req bot/top (mm²) | Av/s req | Result |\n|---|---|---|---|---|---|---|---|---|---|\n");
            for m in &self.src_members {
                s.push_str(&format!(
                    "| {} | {} | {} | {} | {} | {:.3} | {} | {:.0}/{:.0} | {:.3} | {} |\n",
                    m.member,
                    m.concrete,
                    m.steel_grade,
                    m.section,
                    m.governing.map(|k| k.label()).unwrap_or("—"),
                    m.ratio,
                    m.combo,
                    m.required.as_bot,
                    m.required.as_top,
                    m.required.av_s,
                    if m.ratio <= 1.0 { "OK" } else { "**NG**" }
                ));
            }
            s.push('\n');
        }
        if !self.plates.is_empty() {
            s.push_str("## Plates / walls\n\n| Plate | Concrete | h (mm) | Governing | Ratio | Combination | Asx/Asy req bot (mm²/m) | Asx/Asy req top | Result |\n|---|---|---|---|---|---|---|---|---|\n");
            for p in &self.plates {
                s.push_str(&format!(
                    "| {} | {} | {:.0} | {} | {:.3} | {} | {:.0}/{:.0} | {:.0}/{:.0} | {} |\n",
                    p.plate,
                    p.concrete,
                    p.thickness_mm,
                    p.governing.map(|k| k.label()).unwrap_or("—"),
                    p.ratio,
                    p.combo,
                    p.required.asx_bot,
                    p.required.asy_bot,
                    p.required.asx_top,
                    p.required.asy_top,
                    if p.ratio <= 1.0 { "OK" } else { "**NG**" }
                ));
            }
            s.push('\n');
        }
        if !self.punching.is_empty() {
            s.push_str("## Punching\n\n| Node | Fl (kN) | Capacity (kN) | um (mm) | η | Ratio | Combination | Result |\n|---|---|---|---|---|---|---|---|\n");
            for p in &self.punching {
                s.push_str(&format!(
                    "| {} | {:.0} | {:.0} | {:.0} | {:.3} | {:.3} | {} | {} |\n",
                    p.node,
                    p.fl_kn,
                    p.capacity_kn,
                    p.um_mm,
                    p.eta,
                    p.ratio,
                    p.combo,
                    if p.ratio <= 1.0 { "OK" } else { "**NG**" }
                ));
            }
            s.push('\n');
        }
        if !self.warnings.is_empty() {
            s.push_str("## Warnings\n\n");
            for w in &self.warnings {
                s.push_str(&format!("- {w}\n"));
            }
        }
        let _ = data;
        s.push_str(
            "\nNotes: SRC normal-section capacity is a fibre strain-compatibility \
             N–M model (not the JGJ 138 superposition formulas); biaxial SRC, \
             joint core, shape local buckling and bond/studs are not modelled. \
             Plate design is Wood–Armer per element point (centroid + nodes); \
             membrane tension adds reinforcement, membrane–bending interaction \
             beyond that is not modelled. Wall strips check out-of-plane \
             axial–flexure only (in-plane wall moment not integrated). Punching \
             Fl defaults to the column axial-force jump at the node and \
             unbalanced-moment transfer is off unless its coefficient is set. \
             Frame K uses the alignment-chart stability functions with \
             ψ = Σi_beam/Σi_column (partial beam factors).\n",
        );
        s
    }
}

// ── Run ──────────────────────────────────────────────────────────────────

fn combo_sides<'a>(
    an: &'a AnalysisResult,
    ids: &[u32],
    all_when_empty: bool,
) -> Vec<(&'a FrameAnalysisResult3D, String)> {
    let mut out = Vec::new();
    for c in &an.combinations {
        if !(ids.contains(&c.combination.0) || (all_when_empty && ids.is_empty())) {
            continue;
        }
        match &c.min {
            Some(mn) => {
                out.push((&c.result, format!("{} (max)", c.name)));
                out.push((mn, format!("{} (min)", c.name)));
            }
            None => out.push((&c.result, c.name.clone())),
        }
    }
    out
}

/// Resolve SRC section + materials + params for one assigned member.
#[allow(clippy::type_complexity)]
fn resolve_src(
    model: &EditModel,
    data: &BuildingDesignData,
    m: &EditMember,
    p: &SrcMemberParam,
    len_m: f64,
) -> Option<(
    src_design::Section,
    src_design::Materials,
    src_design::MemberParams,
    String,
    String,
    Option<FrameKMember>,
)> {
    // Concrete section from the RC section resolution (bounding
    // rectangle for value sections), with SRC overrides.
    let rc_param = MemberDesignParam {
        member: m.id.0,
        sec_b: p.sec_b,
        sec_h: p.sec_h,
        rebar: p.rebar.clone(),
        stirrup_grade: p.stirrup_grade.clone(),
        ..Default::default()
    };
    let sec_gb = concrete_design::section_of(model, m, &rc_param)?;
    let sec = src_design::Section {
        b: sec_gb.b,
        h: sec_gb.h,
        shape_h: p.shape_h,
        shape_b: p.shape_b,
        shape_tw: p.shape_tw,
        shape_tf: p.shape_tf,
        shape_offset: p.shape_offset,
    };
    // Concrete + rebar values via the RC resolver (grade overrides
    // in loads.concrete apply), with building defaults as fallback.
    let mut rc_data = model.loads().concrete.clone();
    if p.rebar.is_empty() {
        rc_data.rebar = data.rebar.clone();
    }
    if p.stirrup_grade.is_empty() {
        rc_data.stirrup_grade = data.stirrup_grade.clone();
    }
    let res = concrete_design::resolve_materials(model, &rc_data, m, &rc_param)?;
    let steel_name = if p.steel_grade.is_empty() {
        &data.steel_grade
    } else {
        &p.steel_grade
    };
    let steel = design_codes::gb50017::grade(steel_name)?;
    let fa = if p.fa > 0.0 {
        p.fa
    } else {
        steel.band(p.shape_tf.max(p.shape_tw)).f
    };
    let mat = src_design::Materials {
        fcu_k: res.mat.fcu_k,
        fc: res.mat.fc,
        ft: res.mat.ft,
        ftk: res.mat.ftk,
        ec: res.mat.ec,
        fy: res.mat.fy,
        fy_c: res.mat.fy_c,
        fyv: res.mat.fyv,
        es: res.mat.es,
        fa,
        ea_mod: design_codes::gb50017::E_STEEL,
    };
    let cover = if p.cover > 0.0 { p.cover } else { data.cover };
    let bar_dia = if p.bar_dia > 0.0 {
        p.bar_dia
    } else {
        data.bar_dia
    };
    let stirrup_dia = if p.stirrup_dia > 0.0 {
        p.stirrup_dia
    } else {
        data.stirrup_dia
    };
    let legs = if p.stirrup_legs > 0 {
        p.stirrup_legs
    } else {
        data.stirrup_legs
    };
    let spacing = if p.stirrup_spacing > 0.0 {
        p.stirrup_spacing
    } else {
        data.stirrup_spacing
    };
    let av_s = if p.av_s > 0.0 {
        p.av_s
    } else {
        legs as f64 * std::f64::consts::PI * stirrup_dia * stirrup_dia / 4.0 / spacing
    };
    let a_s = if p.a_s > 0.0 {
        p.a_s
    } else {
        cover + stirrup_dia + bar_dia / 2.0
    };
    let as_default = data.default_rho * sec.b * (sec.h - a_s).max(1.0);
    let (l0x, l0y, fk) = src_l0(model, data, p, len_m);
    let grade = if (1..=4).contains(&p.seismic_grade) {
        p.seismic_grade
    } else {
        data.seismic_grade_of(model)
    };
    let par = src_design::MemberParams {
        as_bot: if p.as_bot > 0.0 { p.as_bot } else { as_default },
        as_top: if p.as_top > 0.0 { p.as_top } else { as_default },
        av_s,
        cover,
        a_s,
        a_s_top: a_s,
        l0x,
        l0y,
        length: len_m * 1e3,
        seismic_grade: grade,
        design_mode: match p.design_mode {
            0 => false,
            1 => true,
            _ => data.design_mode,
        },
        symmetric: match p.symmetric {
            0 => false,
            1 => true,
            _ => data.symmetric,
        },
    };
    Some((sec, mat, par, res.concrete, steel_name.clone(), fk))
}

/// Run the building-design checks (SRC + plate/wall RC + punching).
pub fn run(model: &EditModel, an: &AnalysisResult) -> Result<BuildingResults, String> {
    let data = &model.loads().building;
    data.validate()?;
    let uls = combo_sides(an, &data.combos_uls, true);
    if uls.is_empty() {
        return Err(trf!(
            "no design combinations: define load combinations first",
            "没有设计组合：请先定义荷载组合"
        ));
    }
    let quasi = combo_sides(an, &data.combos_quasi, false);
    let mut out = BuildingResults::default();

    // ── SRC members ──
    let coef_src = data.coeff_src.to_crate();
    for p in &data.src_members {
        if p.exclude {
            out.n_skipped += 1;
            continue;
        }
        let Some(m) = model.member(MemberId(p.member)) else {
            out.n_skipped += 1;
            continue;
        };
        let mi = model
            .members()
            .iter()
            .position(|x| x.id == m.id)
            .unwrap_or(usize::MAX);
        let len_m = model.member_length(m.id).unwrap_or(0.0);
        let Some((sec, mat, par, concrete, steel_grade, fk)) =
            resolve_src(model, data, m, p, len_m)
        else {
            out.n_skipped += 1;
            out.warnings.push(format!(
                "SRC member {} skipped (no concrete section/material resolved)",
                p.member
            ));
            continue;
        };
        let mut best: HashMap<SrcCheckKind, SrcRow> = HashMap::new();
        let mut required = src_design::Required::default();
        let mut warnings: Vec<String> = Vec::new();
        if let Some(fk) = fk
            && (fk.capped_x || fk.capped_y)
        {
            warnings.push(format!(
                "frame K capped (Kx={:.2}, Ky={:.2}); check bracing/restraint",
                fk.kx, fk.ky
            ));
        }
        for (r, label) in &uls {
            if mi >= r.member_end_forces.len() {
                continue;
            }
            let (forces, weak) = concrete_design::member_forces(r, mi, len_m);
            let (m_small, m_big, big_pos) = if forces[0].m.abs() >= forces[2].m.abs() {
                (forces[2].m, forces[0].m, 0usize)
            } else {
                (forces[0].m, forces[2].m, 2usize)
            };
            for (pos, fc) in forces.iter().enumerate() {
                if weak[pos].abs() > 0.1 * fc.m.abs().max(1.0)
                    && weak[pos].abs() > 1e6
                    && !warnings.iter().any(|w| w.contains("biaxial"))
                {
                    warnings
                        .push("weak-axis moment significant: biaxial SRC not modelled".to_string());
                }
                let f = src_design::Forces {
                    n: fc.n,
                    m: fc.m,
                    v: fc.v,
                };
                let m_end = if pos == big_pos && fc.n < 0.0 {
                    Some((m_small, m_big))
                } else {
                    None
                };
                let res = src_design::check_member(&sec, &mat, &par, &f, m_end, &coef_src);
                for w in &res.warnings {
                    let w = w.to_string();
                    if !warnings.contains(&w) {
                        warnings.push(w);
                    }
                }
                required.as_bot = required.as_bot.max(res.required.as_bot);
                required.as_top = required.as_top.max(res.required.as_top);
                required.av_s = required.av_s.max(res.required.av_s);
                required.insufficient |= res.required.insufficient;
                for c in &res.checks {
                    let row = SrcRow {
                        member: p.member,
                        kind: c.kind,
                        ratio: c.ratio,
                        demand: c.demand,
                        capacity: c.capacity,
                        combo: label.clone(),
                        position: pos as u8,
                        detail: c.detail.clone(),
                    };
                    match best.get(&c.kind) {
                        Some(old) if old.ratio >= row.ratio => {}
                        _ => {
                            best.insert(c.kind, row);
                        }
                    }
                }
            }
        }
        let mut rows: Vec<SrcRow> = SrcCheckKind::ALL
            .iter()
            .filter_map(|k| best.remove(k))
            .collect();
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.src_members.push(SrcSummary {
            member: p.member,
            concrete,
            steel_grade,
            section: format!(
                "{:.0}×{:.0} H{:.0}×{:.0}×{:.0}×{:.0}",
                sec.b, sec.h, sec.shape_h, sec.shape_b, sec.shape_tw, sec.shape_tf
            ),
            governing: governing.as_ref().map(|g| g.kind),
            ratio: governing.as_ref().map_or(0.0, |g| g.ratio),
            combo: governing.map_or(String::new(), |g| g.combo),
            required,
            design_mode: par.design_mode,
            frame_k: fk,
            warnings,
        });
        out.src_rows.append(&mut rows);
    }

    // ── Plates ──
    let coef_plate = data.coeff_plate.to_crate();
    let plates = &model.plates().plates;
    for (pi, plate) in plates.iter().enumerate() {
        let p = data.plate_param_for(plate.id);
        let has_entry = data.plates.iter().any(|x| x.plate == plate.id);
        let concrete_mat = plate
            .material
            .and_then(|id| model.material(crate::properties::MaterialId(id)))
            .is_some_and(|m| m.kind == MaterialType::Concrete);
        if p.exclude || (!has_entry && !concrete_mat) {
            out.n_skipped += 1;
            continue;
        }
        let Some((mat, grade_name)) =
            plate_materials(model, data, &p.concrete_grade, &p.rebar, plate.material)
        else {
            out.n_skipped += 1;
            continue;
        };
        let par = plate_params(data, plate, &p);
        let mut best: HashMap<plate_rc::CheckKind, PlateRow> = HashMap::new();
        let mut required = plate_rc::Required::default();
        let consider = |res: &plate_rc::PlateResult,
                        label: &str,
                        point: u8,
                        kinds: Option<&[plate_rc::CheckKind]>,
                        best: &mut HashMap<plate_rc::CheckKind, PlateRow>| {
            for c in &res.checks {
                if kinds.is_some_and(|ks| !ks.contains(&c.kind)) {
                    continue;
                }
                let row = PlateRow {
                    plate: plate.id,
                    node: 0,
                    kind: c.kind,
                    ratio: c.ratio,
                    demand: c.demand,
                    capacity: c.capacity,
                    combo: label.to_string(),
                    point,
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
        for (r, label) in &uls {
            let Some(sr) = r.shell_results.get(pi) else {
                continue;
            };
            let mut points = vec![shell_forces(&sr.at_centroid.resultants)];
            points.extend(sr.at_nodes.iter().map(|q| shell_forces(&q.resultants)));
            for (point, f) in points.iter().enumerate() {
                let res = plate_rc::check_plate_point(&par, &mat, f, None, &coef_plate);
                required.asx_bot = required.asx_bot.max(res.required.asx_bot);
                required.asy_bot = required.asy_bot.max(res.required.asy_bot);
                required.asx_top = required.asx_top.max(res.required.asx_top);
                required.asy_top = required.asy_top.max(res.required.asy_top);
                required.insufficient |= res.required.insufficient;
                consider(&res, label, point as u8, None, &mut best);
            }
        }
        // Crack width from quasi-permanent combinations.
        for (r, label) in &quasi {
            let Some(sr) = r.shell_results.get(pi) else {
                continue;
            };
            let mut points = vec![shell_forces(&sr.at_centroid.resultants)];
            points.extend(sr.at_nodes.iter().map(|q| shell_forces(&q.resultants)));
            for (point, f) in points.iter().enumerate() {
                let zero = plate_rc::ShellForces::default();
                let res = plate_rc::check_plate_point(&par, &mat, &zero, Some(f), &coef_plate);
                consider(
                    &res,
                    label,
                    point as u8,
                    Some(&[plate_rc::CheckKind::PlateCrack]),
                    &mut best,
                );
            }
        }
        if best.is_empty() {
            out.n_skipped += 1;
            out.warnings.push(format!(
                "plate {} skipped (no shell results — run analysis with plates)",
                plate.id
            ));
            continue;
        }
        // Wall strip (if assigned) merges into this plate's rows.
        if let Some(w) = data
            .walls
            .iter()
            .find(|w| w.plate == plate.id && !w.exclude)
        {
            for (r, label) in &uls {
                let Some(sr) = r.shell_results.get(pi) else {
                    continue;
                };
                // Vertical membrane direction: local axis closer to
                // global Z carries the wall axial force.
                let axes = sr.local_axes;
                let vertical_is_y = axes[1][2].abs() >= axes[0][2].abs();
                let mut points = vec![sr.at_centroid.resultants];
                points.extend(sr.at_nodes.iter().map(|q| q.resultants));
                for (point, q) in points.iter().enumerate() {
                    let (n_per_m, m_per_m) = if vertical_is_y {
                        (q.ny, -q.my)
                    } else {
                        (q.nx, -q.mx)
                    };
                    let strip_mm = w.strip_width_m * 1e3;
                    let as_face = if w.as_face > 0.0 {
                        w.as_face
                    } else {
                        data.plate_default_rho * strip_mm * par.thickness
                    };
                    let input = plate_rc::WallStripInput {
                        strip_width: strip_mm,
                        thickness: par.thickness,
                        l0: if w.l0_m > 0.0 { w.l0_m * 1e3 } else { 3000.0 },
                        as_face,
                        a_s: if w.a_s > 0.0 { w.a_s } else { par.a_s_bot },
                        // N tension +: membrane tension + already.
                        n: n_per_m * w.strip_width_m,
                        m: m_per_m * w.strip_width_m * 1e3,
                        design_mode: data.design_mode,
                    };
                    let res = plate_rc::wall_strip(&input, &mat, &coef_plate);
                    let row = PlateRow {
                        plate: plate.id,
                        node: 0,
                        kind: plate_rc::CheckKind::WallAxialFlexure,
                        ratio: res.ratio,
                        demand: input.n.abs(),
                        capacity: 0.0,
                        combo: label.clone(),
                        point: point as u8,
                        detail: res.detail.clone(),
                    };
                    match best.get(&row.kind) {
                        Some(old) if old.ratio >= row.ratio => {}
                        _ => {
                            best.insert(row.kind, row);
                        }
                    }
                }
            }
        }
        let mut rows: Vec<PlateRow> = plate_rc::CheckKind::ALL
            .iter()
            .filter_map(|k| best.remove(k))
            .collect();
        let governing = rows
            .iter()
            .max_by(|a, b| a.ratio.total_cmp(&b.ratio))
            .cloned();
        out.plates.push(PlateSummary {
            plate: plate.id,
            concrete: grade_name,
            thickness_mm: par.thickness,
            ratio: governing.as_ref().map_or(0.0, |g| g.ratio),
            governing: governing.as_ref().map(|g| g.kind),
            combo: governing.map_or(String::new(), |g| g.combo),
            required,
        });
        out.plate_rows.append(&mut rows);
    }

    // ── Punching ──
    for p in &data.punching {
        if p.exclude {
            out.n_skipped += 1;
            continue;
        }
        let thickness = if p.thickness_mm > 0.0 {
            p.thickness_mm
        } else {
            let ts: Vec<f64> = plates
                .iter()
                .filter(|pl| pl.nodes.contains(&p.node))
                .map(|pl| pl.thickness * 1e3)
                .collect();
            if ts.is_empty() {
                out.n_skipped += 1;
                out.warnings.push(format!(
                    "punching node {} skipped (no slab thickness)",
                    p.node
                ));
                continue;
            }
            ts.iter().sum::<f64>() / ts.len() as f64
        };
        let a_s = if p.a_s_mm > 0.0 {
            p.a_s_mm
        } else {
            data.plate_cover + data.bar_dia / 2.0
        };
        let Some((mat, _)) = plate_materials(model, data, &p.concrete_grade, "", None) else {
            out.n_skipped += 1;
            continue;
        };
        let position = match p.position {
            1 => ColumnPosition::Edge,
            2 => ColumnPosition::Corner,
            _ => ColumnPosition::Interior,
        };
        let mut best: Option<(PunchingSummary, PlateRow)> = None;
        for (r, label) in &uls {
            let (fl, moment) = if p.fl_override_kn > 0.0 {
                (p.fl_override_kn * 1e3, p.moment_override_knm * 1e6)
            } else {
                punching_demand(model, r, NodeId(p.node))
            };
            let input = plate_rc::PunchingInput {
                cx: p.cx_mm,
                cy: p.cy_mm,
                thickness,
                h0: (thickness - a_s).max(1.0),
                position,
                fl,
                moment: if p.moment_override_knm > 0.0 {
                    p.moment_override_knm * 1e6
                } else {
                    moment
                },
                asv: p.asv_mm2,
            };
            let res = plate_rc::punching(&input, &mat, &coef_plate);
            let cap = if p.asv_mm2 > 0.0 {
                res.capacity_with_stirrups
            } else {
                res.capacity
            };
            let summary = PunchingSummary {
                node: p.node,
                ratio: res.ratio,
                combo: label.clone(),
                fl_kn: res.demand / 1e3,
                capacity_kn: cap / 1e3,
                um_mm: res.um,
                eta: res.eta,
            };
            let row = PlateRow {
                plate: 0,
                node: p.node,
                kind: plate_rc::CheckKind::Punching,
                ratio: res.ratio,
                demand: res.demand,
                capacity: cap,
                combo: label.clone(),
                point: 0,
                detail: vec![
                    ("um(mm)", res.um),
                    ("η", res.eta),
                    ("βh", res.beta_h),
                    ("Fl(kN)", res.demand / 1e3),
                ],
            };
            if best.as_ref().is_none_or(|(b, _)| res.ratio > b.ratio) {
                best = Some((summary, row));
            }
        }
        if let Some((summary, row)) = best {
            out.punching.push(summary);
            out.plate_rows.push(row);
        }
    }

    if out.src_members.is_empty() && out.plates.is_empty() && out.punching.is_empty() {
        out.warnings.push(trf!(
            "nothing checked: assign SRC members, concrete plates/walls or punching columns first",
            "没有可验算对象：请先指定 SRC 构件、混凝土板/墙或冲切柱"
        ));
    }
    Ok(out)
}

/// Punching demand estimate at a node: axial-force jump of the
/// near-vertical members above/below the node (compression
/// magnitudes), and their end-moment jump.  Partial: ignores slab
/// loads inside the critical perimeter and beam shear transfer.
fn punching_demand(model: &EditModel, r: &FrameAnalysisResult3D, node: NodeId) -> (f64, f64) {
    let Some(n) = model.node(node) else {
        return (0.0, 0.0);
    };
    let (mut above, mut below) = (Vec::new(), Vec::new());
    for (mi, m) in model.members().iter().enumerate() {
        if m.node_i != node && m.node_j != node {
            continue;
        }
        let other = if m.node_i == node { m.node_j } else { m.node_i };
        let Some(o) = model.node(other) else { continue };
        let dz = o.z - n.z;
        let len = model.member_length(m.id).unwrap_or(0.0);
        if len <= 0.0 || dz.abs() / len < 0.866 {
            continue; // not a column
        }
        if mi >= r.member_end_forces.len() {
            continue;
        }
        let g = r.member_end_forces[mi];
        // Axial compression magnitude (member force sign: g[0] is
        // the i-end axial force, compression negative in the RC
        // extraction n = −g[0] tension +).
        let nc = g[0];
        let moment = if m.node_i == node {
            g[4].abs().max(g[5].abs())
        } else {
            g[10].abs().max(g[11].abs())
        } * 1e3;
        if dz > 0.0 {
            above.push((nc, moment));
        } else {
            below.push((nc, moment));
        }
    }
    let sum = |v: &[(f64, f64)]| {
        (
            v.iter().map(|x| x.0).sum::<f64>(),
            v.iter().map(|x| x.1).sum::<f64>(),
        )
    };
    let (na, ma) = sum(&above);
    let (nb, mb) = sum(&below);
    let fl = if !above.is_empty() && !below.is_empty() {
        (nb - na).abs()
    } else {
        na.abs().max(nb.abs())
    };
    (fl, (mb - ma).abs())
}

// ── Demo model ───────────────────────────────────────────────────────────

/// Building-design demo: the RC demo frame with its columns assigned
/// as SRC (500×500 concrete override, H300×250×10×16 shape, frame-K
/// effective lengths) and a punching check at an interior floor node
/// with an explicit Fl.  Plate/wall demo data is left to the GUI
/// round (the demo frame is planar).
pub fn building_demo_model() -> EditModel {
    let mut m = concrete_design::concrete_demo_frame();
    // Columns are the vertical members.
    let columns: Vec<u32> = m
        .members()
        .iter()
        .filter(|mem| {
            let (a, b) = (m.node(mem.node_i), m.node(mem.node_j));
            matches!((a, b), (Some(a), Some(b)) if (b.z - a.z).abs() > 1.0
                && (b.x - a.x).abs() < 0.01 && (b.y - a.y).abs() < 0.01)
        })
        .map(|mem| mem.id.0)
        .collect();
    // Interior node at the first floor (x = 7.5, z = 3.6).
    let punching_node = m
        .nodes()
        .iter()
        .find(|n| (n.x - 7.5).abs() < 0.01 && (n.z - 3.6).abs() < 0.01)
        .map(|n| n.id.0)
        .unwrap_or(0);
    m.edit_loads(|l| {
        // Planar demo frame: braced out of plane (frame K would
        // otherwise cap at k_max in the unbraced plane).
        l.building.frame_braced = true;
        for &member in &columns {
            l.building.src_members.push(SrcMemberParam {
                member,
                sec_b: 0.5,
                sec_h: 0.5,
                shape_h: 300.0,
                shape_b: 250.0,
                shape_tw: 10.0,
                shape_tf: 16.0,
                as_bot: 1963.0,
                as_top: 1963.0,
                // Denser stirrups so the C40 minimum stirrup ratio
                // (partial) is met in the demo.
                stirrup_spacing: 100.0,
                k_source: 1,
                ..Default::default()
            });
        }
        if punching_node > 0 {
            l.building.punching.push(PunchingParam {
                node: punching_node,
                thickness_mm: 200.0,
                fl_override_kn: 600.0,
                ..Default::default()
            });
        }
        // Quasi-permanent combo of the RC demo (third combination).
        if let Some(q) = l.concrete.combos_quasi.first() {
            l.building.combos_quasi = vec![*q];
        }
    })
    .unwrap();
    m
}

/// Plate/wall demo (GUI round): 6×6 m slab, 4×4 plates h = 200 mm
/// C30 on perimeter supports with a centre SRC column, pressure
/// load, ULS + quasi-permanent combinations, a wall strip on one
/// plate and a punching check at the centre column (Fl from the
/// column axial-force jump).  Exercises plate Wood–Armer design,
/// crack width, wall strip, punching and SRC in one model.
pub fn plate_demo_model() -> EditModel {
    use crate::edit_model::{ComboTerm, LoadCaseId, SupportSpec};
    use crate::plate::{PlatePressure, PressureDir};
    use crate::properties::{MATERIAL_DB, MaterialId, MaterialProp, SectionShape, UserShape};
    let mut m = EditModel::new();
    let row = MATERIAL_DB
        .iter()
        .find(|r| r.standard == "GB 50010-2010" && r.grade == "C30")
        .unwrap();
    let mat = m
        .add_material(MaterialProp::from_db(MaterialId(0), row))
        .unwrap();
    let (a, n) = (6.0f64, 4usize);
    let mut ids = vec![vec![NodeId(0); n + 1]; n + 1];
    for (i, row) in ids.iter_mut().enumerate() {
        for (j, id) in row.iter_mut().enumerate() {
            *id = m
                .add_node(a * j as f64 / n as f64, a * i as f64 / n as f64, 3.0)
                .unwrap();
        }
    }
    for i in 0..n {
        for j in 0..n {
            m.add_plate(&[ids[i][j], ids[i][j + 1], ids[i + 1][j + 1], ids[i + 1][j]])
                .unwrap();
        }
    }
    for (i, row) in ids.iter().enumerate() {
        for (j, &id) in row.iter().enumerate() {
            if i == 0 || j == 0 || i == n || j == n {
                m.set_support(id, SupportSpec::pinned()).unwrap();
            }
        }
    }
    let centre = ids[n / 2][n / 2];
    let base = m.add_node(3.0, 3.0, 0.0).unwrap();
    m.set_support(base, SupportSpec::fixed()).unwrap();
    let col = m.add_member(base, centre).unwrap();
    let col_sec = m
        .add_section(
            "C500x500",
            SectionShape::User(UserShape::SolidRect { b: 0.5, h: 0.5 }),
        )
        .unwrap();
    m.assign_properties(&[col], Some(mat), Some(col_sec))
        .unwrap();
    let case = m.active_case().0;
    m.edit_plates(|d| {
        for p in &mut d.plates {
            p.thickness = 0.2;
            p.material = Some(mat.0);
        }
        for p in d.plates.clone() {
            d.pressures.push(PlatePressure {
                plate: p.id,
                case,
                p: -8000.0,
                dir: PressureDir::GlobalZ,
            });
        }
    })
    .unwrap();
    let mk = |m: &mut EditModel, name: &str, factor: f64| {
        let id = m.add_load_combination(name).unwrap();
        m.set_combination_terms(
            id,
            vec![ComboTerm {
                case: LoadCaseId(case),
                factor,
            }],
        )
        .unwrap();
        id.0
    };
    let _uls = mk(&mut m, "ULS", 1.3);
    let quasi = mk(&mut m, "Quasi", 1.0);
    m.edit_loads(|l| {
        l.building.combos_quasi = vec![quasi];
        l.building.src_members.push(SrcMemberParam {
            member: col.0,
            shape_h: 300.0,
            shape_b: 250.0,
            shape_tw: 10.0,
            shape_tf: 16.0,
            as_bot: 1963.0,
            as_top: 1963.0,
            ..Default::default()
        });
        l.building.walls.push(WallParam {
            plate: 1,
            ..Default::default()
        });
        l.building.punching.push(PunchingParam {
            node: centre.0,
            ..Default::default()
        });
    })
    .unwrap();
    m
}

#[cfg(test)]
#[path = "building_design_tests.rs"]
mod tests;
