//! Reinforced-concrete member design checks (member-level, SI units).
//!
//! Consumes a solved 3-D frame ([`crate::frame3d`]) and a rectangular RC
//! section description, and reports demand-to-capacity ratios for flexure,
//! shear and axial load.  Two codes are supported via [`RcDesignCode`]:
//! **ACI 318-19** and **GB 50010-2010**.  A strain-compatibility P–M
//! interaction diagram ([`PmDiagram`]) and a biaxial load-contour check
//! ([`check_biaxial`]) are also provided.
//!
//! # Code basis
//!
//! Common form: an equivalent rectangular stress block
//! `C = α1·f_c·b·x`, with neutral-axis depth `x/β1`.
//!
//! | Quantity | ACI 318 (SI) | GB 50010 |
//! | --- | --- | --- |
//! | Stress block `α1` | 0.85 | `α1(f_cu)` (1.0 for ≤ C50) |
//! | Block factor `β1` | `0.85…0.65` | `0.8` (decreasing above C50) |
//! | Ultimate strain `ε_cu` | 0.003 | 0.0033 |
//! | Strength factor | `φ` from net tensile strain (0.65→0.90) | 1.0 (design values) |
//! | Shear | `Vc = 0.17√f'c b d`, `Vs = Av fy d/s` cap `0.66√f'c b d` | `0.7 ft b h0 + fyv (Asv/s) h0` |
//! | Max axial | `0.65·0.80·[0.85 f'c (Ag−Ast)+fy Ast]` | `0.9·[fc(Ac)+fy Ast]` |
//!
//! ACI flexure: strength-reduction factor follows the net tensile strain
//! (transition 0.65→0.90).  The ACI combined check is the conservative linear
//! unity check `Pu/φPn,max + Mu/φMn ≤ 1`.
//!
//! # Limitations
//!
//! The member-level check is single-axis about the axis carried by `d`/`d'`;
//! slenderness (moment magnification) and torsion are not included; the
//! compression reinforcement is assumed to yield.  The P–M diagram is uniaxial
//! (strain compatibility with layered reinforcement); the biaxial check uses
//! the load-contour method with the uniaxial capacity at the applied axial
//! load.  GB shear requires the concrete tensile strength [`ConcreteMaterial::ft`].

use crate::beam_fem::FemError;
use crate::frame3d::{Dof3D, FrameAnalysisResult3D, FrameModel3D};

// ---------------------------------------------------------------------------
// Design code
// ---------------------------------------------------------------------------

/// Reinforced-concrete design code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RcDesignCode {
    /// ACI 318-19 (SI).
    #[default]
    Aci318,
    /// GB 50010-2010.
    Gb50010,
}

// ---------------------------------------------------------------------------
// Materials and section
// ---------------------------------------------------------------------------

/// Concrete material (`f'c`, and optionally the GB tensile strength `ft`).
#[derive(Debug, Clone, Copy)]
pub struct ConcreteMaterial {
    fc: f64,
    ft: Option<f64>,
}

impl ConcreteMaterial {
    /// Create a validated concrete material with compressive strength `fc`.
    ///
    /// The concrete tensile strength `ft` (used by the GB 50010 shear check) is
    /// left unset; supply it with [`ConcreteMaterial::with_tensile`].
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `fc` is non-finite or non-positive.
    pub fn new(fc: f64) -> Result<Self, FemError> {
        if !fc.is_finite() || fc <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "concrete strength f'c must be finite and positive, got {fc}"
            )));
        }
        Ok(Self { fc, ft: None })
    }

    /// Create a concrete material with compressive strength `fc` and tensile
    /// strength `ft` (both Pa).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if either value is non-finite or
    /// non-positive.
    pub fn with_tensile(fc: f64, ft: f64) -> Result<Self, FemError> {
        let mut m = Self::new(fc)?;
        if !ft.is_finite() || ft <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "concrete tensile strength ft must be finite and positive, got {ft}"
            )));
        }
        m.ft = Some(ft);
        Ok(m)
    }

    /// Specified compressive strength `f'c` (Pa).
    pub fn fc(&self) -> f64 {
        self.fc
    }

    /// Concrete tensile strength `ft` (Pa), if set.
    pub fn ft(&self) -> Option<f64> {
        self.ft
    }
}

/// Reinforcing-steel material.
#[derive(Debug, Clone, Copy)]
pub struct RebarMaterial {
    fy: f64,
    es: f64,
}

impl RebarMaterial {
    /// Create a validated rebar material.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `fy` or `es` is non-finite or
    /// non-positive.
    pub fn new(fy: f64, es: f64) -> Result<Self, FemError> {
        for (label, v) in [("rebar fy", fy), ("rebar Es", es)] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and positive, got {v}"
                )));
            }
        }
        Ok(Self { fy, es })
    }
    /// Yield strength `fy` (Pa).
    pub fn fy(&self) -> f64 {
        self.fy
    }
    /// Elastic modulus `Es` (Pa).
    pub fn es(&self) -> f64 {
        self.es
    }
}

/// Rectangular RC section for single-axis bending.
///
/// `d` is the effective depth to the tension steel; `d_prime` the distance from
/// the compression face to the compression-steel centroid. `av` is the total
/// shear-reinforcement area (all stirrup legs) at spacing `s`.
#[derive(Debug, Clone, Copy)]
pub struct RcSection {
    b: f64,
    h: f64,
    d: f64,
    d_prime: f64,
    as_tension: f64,
    as_comp: f64,
    av: f64,
    s: f64,
}

impl RcSection {
    /// Create a validated rectangular RC section (all lengths in m, areas m²).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any length is non-finite/non-positive,
    /// `d >= h`, `d_prime >= d`, or any area is non-finite/negative.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        b: f64,
        h: f64,
        d: f64,
        d_prime: f64,
        as_tension: f64,
        as_comp: f64,
        av: f64,
        s: f64,
    ) -> Result<Self, FemError> {
        for (label, v) in [("width b", b), ("depth h", h), ("effective depth d", d)] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and positive, got {v}"
                )));
            }
        }
        if d >= h {
            return Err(FemError::InvalidInput(format!(
                "effective depth d ({d}) must be less than depth h ({h})"
            )));
        }
        if !d_prime.is_finite() || d_prime < 0.0 || d_prime >= d {
            return Err(FemError::InvalidInput(format!(
                "d_prime must be in [0, d), got {d_prime}"
            )));
        }
        for (label, v) in [
            ("tension steel area", as_tension),
            ("compression steel area", as_comp),
            ("shear reinforcement area", av),
        ] {
            if !v.is_finite() || v < 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and non-negative, got {v}"
                )));
            }
        }
        if !s.is_finite() || s <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "stirrup spacing s must be finite and positive, got {s}"
            )));
        }
        if as_tension <= 0.0 {
            return Err(FemError::InvalidInput(
                "tension steel area must be positive".to_string(),
            ));
        }
        Ok(Self {
            b,
            h,
            d,
            d_prime,
            as_tension,
            as_comp,
            av,
            s,
        })
    }

    /// Width (m).
    pub fn b(&self) -> f64 {
        self.b
    }
    /// Overall depth (m).
    pub fn h(&self) -> f64 {
        self.h
    }
    /// Effective depth to tension steel (m).
    pub fn d(&self) -> f64 {
        self.d
    }
    /// Distance from compression face to compression steel (m).
    pub fn d_prime(&self) -> f64 {
        self.d_prime
    }
    /// Tension reinforcement area (m²).
    pub fn as_tension(&self) -> f64 {
        self.as_tension
    }
    /// Compression reinforcement area (m²).
    pub fn as_comp(&self) -> f64 {
        self.as_comp
    }
    /// Total shear-reinforcement area (m²).
    pub fn av(&self) -> f64 {
        self.av
    }
    /// Stirrup spacing (m).
    pub fn s(&self) -> f64 {
        self.s
    }
    /// Gross concrete area `Ag` (m²).
    pub fn gross_area(&self) -> f64 {
        self.b * self.h
    }
    /// Total longitudinal steel area `Ast` (m²).
    pub fn ast(&self) -> f64 {
        self.as_tension + self.as_comp
    }
}

// ---------------------------------------------------------------------------
// Design input / results
// ---------------------------------------------------------------------------

/// Member-level RC design input.
#[derive(Debug, Clone, Copy)]
pub struct RcMemberDesignSpec {
    /// Member index in the frame model.
    pub member_idx: usize,
    /// Concrete material.
    pub concrete: ConcreteMaterial,
    /// Rebar material.
    pub rebar: RebarMaterial,
    /// Section.
    pub section: RcSection,
    /// Bending axis: [`Dof3D::Rz`] (strong, bending in the local x–y plane,
    /// shear `Vy`) or [`Dof3D::Ry`] (bending in the local x–z plane, shear
    /// `Vz`).
    pub moment_axis: Dof3D,
    /// Design code.
    pub code: RcDesignCode,
}

/// Result of a single RC member check. All ratios are demand/capacity.
#[derive(Debug, Clone, Copy)]
pub struct RcMemberCheck {
    /// Member index.
    pub member_idx: usize,

    /// Compression demand (N, ≥ 0).
    pub n_compression: f64,
    /// Tension demand (N, ≥ 0).
    pub n_tension: f64,
    /// Absolute bending demand about the chosen axis (N·m).
    pub m: f64,
    /// Absolute shear demand in the bending plane (N).
    pub v: f64,

    /// Design flexural resistance φMn (N·m).
    pub phi_mn: f64,
    /// Design shear resistance φVn (N).
    pub phi_vn: f64,
    /// Maximum design axial resistance φPn,max (N).
    pub phi_pn_max: f64,
    /// Design tensile resistance φNt (N).
    pub phi_nt: f64,

    /// Flexure ratio.
    pub flexure_ratio: f64,
    /// Shear ratio.
    pub shear_ratio: f64,
    /// Governing axial ratio.
    pub axial_ratio: f64,
    /// Combined ratio.
    pub interaction_ratio: f64,
    /// Governing (largest) ratio.
    pub governing_ratio: f64,
    /// `true` if `governing_ratio ≤ 1`.
    pub passed: bool,
}

/// Report for a full set of RC member checks.
#[derive(Debug, Clone)]
pub struct RcDesignReport {
    /// Per-member checks, in the order of the supplied specs.
    pub checks: Vec<RcMemberCheck>,
}

impl RcDesignReport {
    /// Maximum governing ratio across all members (0 if empty).
    pub fn max_ratio(&self) -> f64 {
        self.checks
            .iter()
            .map(|c| c.governing_ratio)
            .fold(0.0_f64, f64::max)
    }
    /// `true` if every member passes.
    pub fn passed(&self) -> bool {
        self.checks.iter().all(|c| c.passed)
    }
    /// The member with the largest governing ratio.
    pub fn governing(&self) -> Option<&RcMemberCheck> {
        self.checks
            .iter()
            .max_by(|a, b| a.governing_ratio.total_cmp(&b.governing_ratio))
    }
}

// ---------------------------------------------------------------------------
// Strength factors and helpers
// ---------------------------------------------------------------------------

const PHI_B_MAX: f64 = 0.90;
const PHI_C_TIED: f64 = 0.65;
const PHI_V: f64 = 0.75;
const PHI_T: f64 = 0.90;
const ACI_EPS_CU: f64 = 0.003;
const GB_EPS_CU: f64 = 0.0033;

/// Ultimate concrete compressive strain for the code.
fn ultimate_strain(code: RcDesignCode) -> f64 {
    match code {
        RcDesignCode::Aci318 => ACI_EPS_CU,
        RcDesignCode::Gb50010 => GB_EPS_CU,
    }
}

/// ACI equivalent-stress-block factor `β1`.
fn beta1(fc: f64) -> f64 {
    let fc_mpa = fc / 1e6;
    if fc_mpa <= 28.0 {
        0.85
    } else {
        (0.85 - 0.05 * (fc_mpa - 28.0) / 7.0).max(0.65)
    }
}

/// GB 50010 equivalent-block depth factor `β1` (from `f_cu`; `f_cu ≈ 1.4·fc`).
fn gb_beta1(fc: f64) -> f64 {
    let fcuk = fc / 1e6 * 1.4;
    if fcuk <= 50.0 {
        0.8
    } else {
        (0.8 - (fcuk - 50.0) / 400.0).max(0.7)
    }
}

/// GB 50010 equivalent-block stress factor `α1`.
fn gb_alpha1(fc: f64) -> f64 {
    let fcuk = fc / 1e6 * 1.4;
    if fcuk <= 50.0 {
        1.0
    } else {
        (1.0 - (fcuk - 50.0) / 200.0).max(0.9)
    }
}

/// Equivalent stress-block stress factor `α1` (ACI: 0.85).
fn stress_block_factor(code: RcDesignCode, fc: f64) -> f64 {
    match code {
        RcDesignCode::Aci318 => 0.85,
        RcDesignCode::Gb50010 => gb_alpha1(fc),
    }
}

/// Equivalent stress-block depth factor `β1`.
fn block_factor(code: RcDesignCode, fc: f64) -> f64 {
    match code {
        RcDesignCode::Aci318 => beta1(fc),
        RcDesignCode::Gb50010 => gb_beta1(fc),
    }
}

/// ACI strength-reduction factor for flexure from net tensile strain `εt`.
fn phi_flexure(eps_t: f64, eps_ty: f64) -> f64 {
    if eps_t <= eps_ty {
        PHI_C_TIED
    } else if eps_t >= 0.005 {
        PHI_B_MAX
    } else {
        PHI_C_TIED + 0.25 * (eps_t - eps_ty) / (0.005 - eps_ty)
    }
}

/// Strength-reduction factor for a flexural point given its net tensile strain.
fn phi_flexure_code(code: RcDesignCode, eps_t: f64, eps_ty: f64) -> f64 {
    match code {
        RcDesignCode::Aci318 => phi_flexure(eps_t, eps_ty),
        RcDesignCode::Gb50010 => 1.0,
    }
}

/// Nominal flexural strength (N·m) and the net tensile strain `εt` of the
/// extreme tension steel.
///
/// Uses the equivalent rectangular stress block. Both tension and compression
/// steel are assumed to yield.
fn nominal_flexural_strength(
    section: &RcSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
) -> (f64, f64) {
    let fc = concrete.fc();
    let fy = rebar.fy();
    let b = section.b();
    let d = section.d();
    let d_prime = section.d_prime();
    let as_t = section.as_tension();
    let as_c = section.as_comp();

    let a1 = stress_block_factor(code, fc);

    // Net tension-steel force forming the main couple.
    let net_force = (as_t - as_c) * fy;
    let block = (net_force / (a1 * fc * b)).max(0.0).min(d);

    let mut mn = net_force * (d - block / 2.0);
    if as_c > 0.0 && d_prime > 0.0 {
        mn += as_c * fy * (d - d_prime);
    }

    let c = (block / block_factor(code, fc)).max(1e-12);
    let eps_t = ultimate_strain(code) * (d - c) / c;
    (mn, eps_t)
}

/// Nominal shear strength `Vc` (N).  ACI 318-19 22.5.5.1: `0.17 √f'c b d`.
fn concrete_shear(section: &RcSection, concrete: &ConcreteMaterial) -> f64 {
    let fc_mpa = (concrete.fc() / 1e6).sqrt();
    // 0.17 √f'c [MPa] · b [mm] · d [mm] -> N
    0.17 * fc_mpa * (section.b() * 1000.0) * (section.d() * 1000.0)
}

/// Nominal shear strength `Vs` from stirrups (N), with the ACI upper cap.
fn stirrup_shear(section: &RcSection, concrete: &ConcreteMaterial, rebar: &RebarMaterial) -> f64 {
    let vs = section.av() * rebar.fy() * section.d() / section.s();
    let fc_mpa = (concrete.fc() / 1e6).sqrt();
    let cap = 0.66 * fc_mpa * (section.b() * 1000.0) * (section.d() * 1000.0);
    vs.min(cap)
}

/// GB 50010 nominal shear strength (N): `0.7 ft b h0 + fyv (Asv/s) h0`.
fn gb_shear(
    section: &RcSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
) -> Result<f64, FemError> {
    let ft = concrete.ft().ok_or_else(|| {
        FemError::InvalidInput(
            "GB 50010 shear requires the concrete tensile strength ft; \
             construct the material with ConcreteMaterial::with_tensile"
                .to_string(),
        )
    })?;
    let vc = 0.7 * ft * section.b() * section.d();
    let vs = rebar.fy() * section.av() / section.s() * section.d();
    Ok(vc + vs)
}

/// Maximum design axial resistance of a column (N).
fn max_axial(
    section: &RcSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
) -> f64 {
    let fc = concrete.fc();
    let fy = rebar.fy();
    let ag = section.gross_area();
    let ast = section.ast();
    match code {
        RcDesignCode::Aci318 => {
            let p0 = 0.85 * fc * (ag - ast) + fy * ast;
            PHI_C_TIED * 0.80 * p0
        }
        RcDesignCode::Gb50010 => {
            let ac = (ag - ast).max(0.0);
            0.9 * (fc * ac + fy * ast)
        }
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// Run RC member design checks for a solved 3-D frame.
///
/// # Errors
///
/// [`FemError::InvalidMember`] if a spec references an out-of-bounds member or
/// if `moment_axis` is not `Ry`/`Rz`.
pub fn check_rc_members(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
    specs: &[RcMemberDesignSpec],
) -> Result<RcDesignReport, FemError> {
    let mut checks = Vec::with_capacity(specs.len());
    for spec in specs {
        if spec.member_idx >= model.n_members() {
            return Err(FemError::InvalidMember(format!(
                "RC design spec references member {} out of bounds (max {})",
                spec.member_idx,
                model.n_members().saturating_sub(1)
            )));
        }
        if spec.moment_axis != Dof3D::Ry && spec.moment_axis != Dof3D::Rz {
            return Err(FemError::InvalidMember(format!(
                "RC design moment_axis must be Dof3D::Ry or Dof3D::Rz, got {:?}",
                spec.moment_axis
            )));
        }
        checks.push(check_member(spec, result)?);
    }
    Ok(RcDesignReport { checks })
}

fn check_member(
    spec: &RcMemberDesignSpec,
    result: &FrameAnalysisResult3D,
) -> Result<RcMemberCheck, FemError> {
    let f = result.member_end_forces(spec.member_idx)?;
    let section = &spec.section;
    let concrete = &spec.concrete;
    let rebar = &spec.rebar;

    // Demands. Axial is tension positive.
    let n_i = -f[0];
    let n_j = f[6];
    let n_tension = n_i.max(n_j).max(0.0);
    let n_compression = (-n_i).max(-n_j).max(0.0);

    let (m, v) = match spec.moment_axis {
        Dof3D::Rz => (f[5].abs().max(f[11].abs()), f[1].abs().max(f[7].abs())),
        _ => (f[4].abs().max(f[10].abs()), f[2].abs().max(f[8].abs())),
    };

    // Resistances.
    let code = spec.code;
    let (mn, eps_t) = nominal_flexural_strength(section, concrete, rebar, code);

    let fy = rebar.fy();
    let eps_ty = fy / rebar.es();
    let as_t = section.as_tension();
    let phi = phi_flexure_code(code, eps_t, eps_ty);
    let phi_mn = phi * mn;

    let phi_vn = match code {
        RcDesignCode::Aci318 => {
            let vc = concrete_shear(section, concrete);
            let vs = stirrup_shear(section, concrete, rebar);
            PHI_V * (vc + vs)
        }
        RcDesignCode::Gb50010 => gb_shear(section, concrete, rebar)?,
    };

    let phi_pn_max = max_axial(section, concrete, rebar, code);
    let phi_nt = match code {
        RcDesignCode::Aci318 => PHI_T * as_t * fy,
        RcDesignCode::Gb50010 => as_t * fy,
    };

    // Ratios.
    let flexure_ratio = m / phi_mn;
    let shear_ratio = v / phi_vn;
    let compression_ratio = n_compression / phi_pn_max;
    let tension_ratio = n_tension / phi_nt;
    let axial_ratio = compression_ratio.max(tension_ratio);

    let interaction_ratio = if n_compression >= n_tension {
        compression_ratio + flexure_ratio
    } else {
        flexure_ratio.max(axial_ratio)
    };

    let governing_ratio = flexure_ratio
        .max(shear_ratio)
        .max(axial_ratio)
        .max(interaction_ratio);

    Ok(RcMemberCheck {
        member_idx: spec.member_idx,
        n_compression,
        n_tension,
        m,
        v,
        phi_mn,
        phi_vn,
        phi_pn_max,
        phi_nt,
        flexure_ratio,
        shear_ratio,
        axial_ratio,
        interaction_ratio,
        governing_ratio,
        passed: governing_ratio <= 1.0,
    })
}

// ---------------------------------------------------------------------------
// Layered section, P–M interaction diagram, biaxial check
// ---------------------------------------------------------------------------

/// A longitudinal reinforcement layer for strain-compatibility analysis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RebarLayer {
    /// Steel area (m²).
    pub area: f64,
    /// Depth from the compression face to the layer centroid (m).
    pub depth: f64,
}

/// A rectangular section with layered reinforcement, for the uniaxial P–M
/// interaction diagram.
///
/// `b` is the section width (perpendicular to the bending axis) and `h` the
/// overall depth in the bending direction; the compression face is at depth 0.
#[derive(Debug, Clone)]
pub struct RcLayeredSection {
    b: f64,
    h: f64,
    layers: Vec<RebarLayer>,
}

impl RcLayeredSection {
    /// Create an empty (unreinforced) rectangular section `b × h` (m).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `b` or `h` is non-finite or non-positive.
    pub fn rectangle(b: f64, h: f64) -> Result<Self, FemError> {
        for (label, v) in [("width b", b), ("depth h", h)] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and positive, got {v}"
                )));
            }
        }
        Ok(Self {
            b,
            h,
            layers: Vec::new(),
        })
    }

    /// Create a section from explicit reinforcement layers.
    ///
    /// # Errors
    ///
    /// As [`rectangle`](Self::rectangle), or if any layer is invalid (see
    /// [`add_layer`](Self::add_layer)), or if no layer has positive area.
    pub fn new(b: f64, h: f64, layers: Vec<RebarLayer>) -> Result<Self, FemError> {
        let mut s = Self::rectangle(b, h)?;
        for l in layers {
            s.add_layer(l.area, l.depth)?;
        }
        if s.ast() <= 0.0 {
            return Err(FemError::InvalidInput(
                "section requires at least one reinforcement layer with positive area".to_string(),
            ));
        }
        Ok(s)
    }

    /// Add a reinforcement layer of `area` at `depth` from the compression face.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `area` is non-finite or negative, or if
    /// `depth` is non-finite or outside `[0, h]`.
    pub fn add_layer(&mut self, area: f64, depth: f64) -> Result<(), FemError> {
        if !area.is_finite() || area < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "layer area must be finite and non-negative, got {area}"
            )));
        }
        if !depth.is_finite() || depth < 0.0 || depth > self.h {
            return Err(FemError::InvalidInput(format!(
                "layer depth must be in [0, h = {}], got {depth}",
                self.h
            )));
        }
        self.layers.push(RebarLayer { area, depth });
        Ok(())
    }

    /// Builder variant of [`add_layer`](Self::add_layer).
    pub fn with_layer(mut self, area: f64, depth: f64) -> Result<Self, FemError> {
        self.add_layer(area, depth)?;
        Ok(self)
    }

    /// Width (m).
    pub fn b(&self) -> f64 {
        self.b
    }
    /// Overall depth (m).
    pub fn h(&self) -> f64 {
        self.h
    }
    /// The reinforcement layers.
    pub fn layers(&self) -> &[RebarLayer] {
        &self.layers
    }
    /// Total reinforcement area `Ast` (m²).
    pub fn ast(&self) -> f64 {
        self.layers.iter().map(|l| l.area).sum()
    }
    /// Gross concrete area `Ag` (m²).
    pub fn gross_area(&self) -> f64 {
        self.b * self.h
    }
}

/// A point on a P–M interaction diagram: axial `p` (N, compression positive)
/// and moment `m` (N·m, magnitude).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PmPoint {
    /// Axial load (N, compression positive).
    pub p: f64,
    /// Bending moment magnitude (N·m).
    pub m: f64,
}

/// A uniaxial P–M interaction diagram, as a set of points sorted by ascending
/// axial load.
#[derive(Debug, Clone)]
pub struct PmDiagram {
    points: Vec<PmPoint>,
}

impl PmDiagram {
    /// The diagram points, sorted by ascending `p`.
    pub fn points(&self) -> &[PmPoint] {
        &self.points
    }

    /// Number of points.
    pub fn len(&self) -> usize {
        self.points.len()
    }

    /// `true` if the diagram is empty.
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    /// Largest (compression) axial capacity on the diagram (N).
    pub fn max_axial(&self) -> f64 {
        self.points.last().map(|p| p.p).unwrap_or(0.0)
    }

    /// Largest moment capacity on the diagram (N·m).
    pub fn max_moment(&self) -> f64 {
        self.points.iter().map(|p| p.m).fold(0.0_f64, f64::max)
    }

    /// Moment capacity at axial load `p` (N·m), by linear interpolation.
    ///
    /// `p` is clamped to the diagram's axial range, so the result is always
    /// defined for a non-empty diagram (0 for an empty one).
    pub fn moment_at(&self, p: f64) -> f64 {
        let pts = &self.points;
        let Some(first) = pts.first() else {
            return 0.0;
        };
        let last = pts.last().unwrap();
        if p <= first.p {
            return first.m;
        }
        if p >= last.p {
            return last.m;
        }
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            if p >= a.p && p <= b.p {
                let t = (p - a.p) / (b.p - a.p);
                return a.m + t * (b.m - a.m);
            }
        }
        last.m
    }
}

/// Build the **nominal** (unfactored) uniaxial P–M interaction diagram by
/// strain compatibility, using the code's stress block and ultimate strain.
///
/// `n` is the number of neutral-axis samples (≥ 2).
///
/// # Errors
///
/// [`FemError::InvalidInput`] if the section has no reinforcement, or if `n` is
/// less than 2.  Compression is positive.
pub fn nominal_pm_diagram(
    section: &RcLayeredSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
    n: usize,
) -> Result<PmDiagram, FemError> {
    if section.ast() <= 0.0 {
        return Err(FemError::InvalidInput(
            "P-M diagram requires a reinforced section".to_string(),
        ));
    }
    if n < 2 {
        return Err(FemError::InvalidInput(format!(
            "P-M diagram requires at least 2 samples, got {n}"
        )));
    }
    let points: Vec<PmPoint> = pm_samples(section, concrete, rebar, code, n)
        .into_iter()
        .map(|(p, m, _)| PmPoint { p, m })
        .collect();
    Ok(PmDiagram { points })
}

/// Build the **design** (strength-factored) uniaxial P–M diagram.
///
/// For ACI each point is scaled by the strength-reduction factor `φ` derived
/// from its net tensile strain, and the compression branch is capped at
/// `φPn,max`.  For GB the design values already include material factors
/// (`φ = 1`), and the compression branch is capped at `0.9[fc Ac + fy Ast]`.
///
/// # Errors
///
/// As [`nominal_pm_diagram`], plus [`FemError::InvalidInput`] for an
/// unreinforced section.
pub fn design_pm_diagram(
    section: &RcLayeredSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
    n: usize,
) -> Result<PmDiagram, FemError> {
    if section.ast() <= 0.0 {
        return Err(FemError::InvalidInput(
            "P-M diagram requires a reinforced section".to_string(),
        ));
    }
    let fc = concrete.fc();
    let fy = rebar.fy();
    let ag = section.gross_area();
    let ast = section.ast();
    let phi_pn_max = match code {
        RcDesignCode::Aci318 => {
            let p0 = 0.85 * fc * (ag - ast) + fy * ast;
            PHI_C_TIED * 0.80 * p0
        }
        RcDesignCode::Gb50010 => 0.9 * (fc * (ag - ast).max(0.0) + fy * ast),
    };
    let eps_ty = fy / rebar.es();

    let mut points: Vec<PmPoint> = pm_samples(section, concrete, rebar, code, n)
        .into_iter()
        .map(|(p, m, eps_t)| {
            let phi = if p >= 0.0 {
                phi_flexure_code(code, eps_t, eps_ty)
            } else {
                match code {
                    RcDesignCode::Aci318 => PHI_T,
                    RcDesignCode::Gb50010 => 1.0,
                }
            };
            PmPoint {
                p: (phi * p).min(phi_pn_max),
                m: phi * m,
            }
        })
        .collect();
    points.sort_by(|a, b| a.p.total_cmp(&b.p));
    Ok(PmDiagram { points })
}

/// Raw `(p, m, eps_t)` samples over a neutral-axis scan.
fn pm_samples(
    section: &RcLayeredSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
    n: usize,
) -> Vec<(f64, f64, f64)> {
    let fc = concrete.fc();
    let fy = rebar.fy();
    let es = rebar.es();
    let b = section.b();
    let h = section.h();
    let a1 = stress_block_factor(code, fc);
    let b1 = block_factor(code, fc);
    let ecu = ultimate_strain(code);

    let d_max = section
        .layers
        .iter()
        .map(|l| l.depth)
        .fold(0.0_f64, f64::max);
    let c_min = 0.001 * h;
    let c_max = 10.0 * h;

    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let c = c_min + (c_max - c_min) * (i as f64) / (n as f64);
        let a = (b1 * c).min(h);
        let cc = a1 * fc * b * a;
        let mut p = cc;
        let mut m = cc * (h / 2.0 - a / 2.0);
        for layer in &section.layers {
            let eps = ecu * (c - layer.depth) / c;
            let f = (es * eps).clamp(-fy, fy);
            let force = f * layer.area;
            p += force;
            m += force * (h / 2.0 - layer.depth);
        }
        let eps_t = ecu * (d_max - c) / c;
        out.push((p, m.abs(), eps_t));
    }
    out
}

/// Result of a biaxial load-contour check.
#[derive(Debug, Clone, Copy)]
pub struct RcBiaxialCheck {
    /// Axial demand (N, compression positive).
    pub pu: f64,
    /// Moment demand about one axis (N·m).
    pub muy: f64,
    /// Moment demand about the other axis (N·m).
    pub muz: f64,
    /// Uniaxial design moment capacity about the first axis at `pu` (N·m).
    pub phi_mny: f64,
    /// Uniaxial design moment capacity about the second axis at `pu` (N·m).
    pub phi_mnz: f64,
    /// Compression axial ratio `pu / φPn,max`.
    pub axial_ratio: f64,
    /// Moment ratio about the first axis.
    pub ratio_y: f64,
    /// Moment ratio about the second axis.
    pub ratio_z: f64,
    /// Load-contour interaction `(Muy/φMny)^α + (Muz/φMnz)^α`.
    pub interaction: f64,
    /// Governing (largest) ratio.
    pub governing: f64,
    /// `true` if `governing ≤ 1`.
    pub passed: bool,
}

/// Biaxial load-contour check.
///
/// `section_y` / `section_z` are the section orientations bending about the two
/// axes; `alpha` is the load-contour exponent (1.0 = conservative linear).
/// `pu` is compression positive; `muy`/`muz` are moment magnitudes.
///
/// The uniaxial capacities at `pu` come from each section's design P–M diagram.
///
/// # Errors
///
/// Propagates [`FemError`] from diagram construction, and
/// [`FemError::InvalidInput`] if `alpha` is non-finite or non-positive.
#[allow(clippy::too_many_arguments)]
pub fn check_biaxial(
    section_y: &RcLayeredSection,
    section_z: &RcLayeredSection,
    concrete: &ConcreteMaterial,
    rebar: &RebarMaterial,
    code: RcDesignCode,
    alpha: f64,
    pu: f64,
    muy: f64,
    muz: f64,
) -> Result<RcBiaxialCheck, FemError> {
    if !alpha.is_finite() || alpha <= 0.0 {
        return Err(FemError::InvalidInput(format!(
            "load-contour exponent alpha must be finite and positive, got {alpha}"
        )));
    }
    for (label, v) in [("P", pu), ("Muy", muy), ("Muz", muz)] {
        if !v.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "biaxial demand {label} must be finite, got {v}"
            )));
        }
    }

    let dy = design_pm_diagram(section_y, concrete, rebar, code, 200)?;
    let dz = design_pm_diagram(section_z, concrete, rebar, code, 200)?;
    let looks = [dy.max_axial(), dz.max_axial()];
    let phi_pn_max = looks[0].min(looks[1]);

    let phi_mny = dy.moment_at(pu);
    let phi_mnz = dz.moment_at(pu);

    let axial_ratio = if pu > 0.0 && phi_pn_max > 0.0 {
        pu / phi_pn_max
    } else {
        0.0
    };
    let ratio_y = if phi_mny > 0.0 {
        muy / phi_mny
    } else {
        f64::INFINITY
    };
    let ratio_z = if phi_mnz > 0.0 {
        muz / phi_mnz
    } else {
        f64::INFINITY
    };
    let interaction = ratio_y.powf(alpha) + ratio_z.powf(alpha);

    let governing = axial_ratio.max(ratio_y).max(ratio_z).max(interaction);
    Ok(RcBiaxialCheck {
        pu,
        muy,
        muz,
        phi_mny,
        phi_mnz,
        axial_ratio,
        ratio_y,
        ratio_z,
        interaction,
        governing,
        passed: governing <= 1.0,
    })
}
