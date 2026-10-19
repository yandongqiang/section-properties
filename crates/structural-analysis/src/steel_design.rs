//! Steel member design checks (member-level limit states).
//!
//! This module turns a solved 3-D frame ([`crate::frame3d`]) into a set of
//! code-based member checks. It is deliberately **member-level**: it consumes
//! the member end forces from a [`FrameAnalysisResult3D`] together with the
//! section and material data needed for the resistances, and reports a
//! demand-to-capacity ratio (DCR) for every member.
//!
//! # Supported codes
//!
//! - [`DesignCode::Aisc360Lrfd`] — AISC 360 LRFD member strengths: tension
//!   yield (D2), compression buckling (E3), flexure (F2, laterally supported),
//!   shear (G2) and the Chapter H interaction (H1-1).
//! - [`DesignCode::Gb50017`] — GB 50017 member strengths: tension, compression
//!   with the class-b column stability factor, flexure, shear and a linear
//!   axial–biaxial-bending interaction.
//!
//! # Demand model
//!
//! Demands are taken from the member **end forces** (local coordinates, see
//! [`FrameAnalysisResult3D::member_end_forces`]). For members carrying
//! distributed loads the true peak moment may occur mid-span; supply loads at
//! the joints, or check the relevant member with equivalent end moments.
//!
//! # Sign conventions
//!
//! Axial force is **tension positive** (`N = -f_end[0]`, matching
//! [`crate::frame3d`]). Bending about local y uses `My`, about local z uses
//! `Mz`. Shear along local y is `Vy`, along local z is `Vz`.
//!
//! # Units
//!
//! Strictly SI: metres, newtons, pascals. Section moduli are in m³ and areas
//! in m². `fy`, `E` are in Pa.
//!
//! # Limitations
//!
//! Only the limit states above are implemented. Lateral-torsional buckling
//! reduction, torsion, and slender-element effective widths are **not**
//! included; flexural strength assumes a laterally supported section.

use crate::beam_fem::FemError;
use crate::frame3d::{FrameAnalysisResult3D, FrameModel3D};

// ---------------------------------------------------------------------------
// Material and section
// ---------------------------------------------------------------------------

/// Design code selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DesignCode {
    /// AISC 360-16 LRFD.
    Aisc360Lrfd,
    /// GB 50017-2017.
    Gb50017,
}

/// Steel material data for design checks.
#[derive(Debug, Clone, Copy)]
pub struct SteelMaterial {
    fy: f64,
    e: f64,
}

impl SteelMaterial {
    /// Create a validated steel material.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `fy` or `e` is non-finite or non-positive.
    pub fn new(fy: f64, e: f64) -> Result<Self, FemError> {
        for (label, v) in [("yield strength fy", fy), ("Young's modulus E", e)] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and positive, got {v}"
                )));
            }
        }
        Ok(Self { fy, e })
    }

    /// Yield strength (Pa).
    pub fn fy(&self) -> f64 {
        self.fy
    }
    /// Young's modulus (Pa).
    pub fn e(&self) -> f64 {
        self.e
    }
}

/// Cross-section classification for flexural strength.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionSlenderness {
    /// Compact: may develop the plastic moment.
    Compact,
    /// Non-compact: elastic section modulus governs.
    NonCompact,
    /// Slender: elastic section modulus governs (no effective-width reduction
    /// is applied here).
    Slender,
}

/// Precomputed section properties needed for steel design.
///
/// The frame model only stores `(E, G, A, Iy, Iz, J)`; design additionally
/// needs section moduli and shear areas, which callers supply from the
/// section database (e.g. via [`SteelSection::rectangle`] or
/// [`SteelSection::from_properties`]).
///
/// Local-axis convention: second moments `iy`/`iz` and moduli `sy`/`sz`
/// correspond to bending **about** local y / local z respectively.
#[derive(Debug, Clone, Copy)]
pub struct SteelSection {
    area: f64,
    iy: f64,
    iz: f64,
    sy: f64,
    sz: f64,
    zy: Option<f64>,
    zz: Option<f64>,
    shear_area_y: f64,
    shear_area_z: f64,
    slenderness: SectionSlenderness,
}

impl SteelSection {
    /// Build a section from explicit properties.
    ///
    /// `shear_area_y` resists `Vy`, `shear_area_z` resists `Vz`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any required property is non-finite or
    /// non-positive, or if a supplied plastic modulus is non-positive.
    #[allow(clippy::too_many_arguments)]
    pub fn from_properties(
        area: f64,
        iy: f64,
        iz: f64,
        sy: f64,
        sz: f64,
        zy: Option<f64>,
        zz: Option<f64>,
        shear_area_y: f64,
        shear_area_z: f64,
        slenderness: SectionSlenderness,
    ) -> Result<Self, FemError> {
        for (label, v) in [
            ("area A", area),
            ("second moment Iy", iy),
            ("second moment Iz", iz),
            ("elastic modulus Sy", sy),
            ("elastic modulus Sz", sz),
            ("shear area Ay", shear_area_y),
            ("shear area Az", shear_area_z),
        ] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite and positive, got {v}"
                )));
            }
        }
        for (label, v) in [("plastic modulus Zy", zy), ("plastic modulus Zz", zz)] {
            if let Some(v) = v {
                if !v.is_finite() || v <= 0.0 {
                    return Err(FemError::InvalidInput(format!(
                        "{label} must be finite and positive, got {v}"
                    )));
                }
            }
        }
        Ok(Self {
            area,
            iy,
            iz,
            sy,
            sz,
            zy,
            zz,
            shear_area_y,
            shear_area_z,
            slenderness,
        })
    }

    /// Build a solid rectangular section of width `b` (along local y) and
    /// depth `h` (along local z).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `b` or `h` is non-finite or non-positive.
    pub fn rectangle(b: f64, h: f64) -> Result<Self, FemError> {
        if !b.is_finite() || b <= 0.0 || !h.is_finite() || h <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "rectangle dimensions must be finite and positive, got b={b}, h={h}"
            )));
        }
        let area = b * h;
        let iz = h * b * b * b / 12.0;
        let iy = b * h * h * h / 12.0;
        let sz = iz / (b / 2.0);
        let sy = iy / (h / 2.0);
        let zz = h * b * b / 4.0;
        let zy = b * h * h / 4.0;
        Self::from_properties(
            area,
            iy,
            iz,
            sy,
            sz,
            Some(zy),
            Some(zz),
            5.0 / 6.0 * area,
            5.0 / 6.0 * area,
            SectionSlenderness::Compact,
        )
    }

    /// Cross-sectional area (m²).
    pub fn area(&self) -> f64 {
        self.area
    }
    /// Second moment about local y (m⁴).
    pub fn iy(&self) -> f64 {
        self.iy
    }
    /// Second moment about local z (m⁴).
    pub fn iz(&self) -> f64 {
        self.iz
    }
    /// Elastic section modulus about local y (m³).
    pub fn sy(&self) -> f64 {
        self.sy
    }
    /// Elastic section modulus about local z (m³).
    pub fn sz(&self) -> f64 {
        self.sz
    }
    /// Plastic section modulus about local y (m³), if known.
    pub fn zy(&self) -> Option<f64> {
        self.zy
    }
    /// Plastic section modulus about local z (m³), if known.
    pub fn zz(&self) -> Option<f64> {
        self.zz
    }
    /// Classification.
    pub fn slenderness(&self) -> SectionSlenderness {
        self.slenderness
    }

    /// Radius of gyration about local y (m).
    pub fn ry(&self) -> f64 {
        (self.iy / self.area).sqrt()
    }
    /// Radius of gyration about local z (m).
    pub fn rz(&self) -> f64 {
        (self.iz / self.area).sqrt()
    }
}

// ---------------------------------------------------------------------------
// Design input
// ---------------------------------------------------------------------------

/// Member-level design input tying a frame member to its section, material and
/// stability lengths.
#[derive(Debug, Clone, Copy)]
pub struct MemberDesignSpec {
    /// Member index in the frame model.
    pub member_idx: usize,
    /// Design code.
    pub code: DesignCode,
    /// Steel material.
    pub material: SteelMaterial,
    /// Section properties.
    pub section: SteelSection,
    /// Effective length factor for buckling about local y.
    pub k_y: f64,
    /// Effective length factor for buckling about local z.
    pub k_z: f64,
    /// Unbraced length for buckling about local y (m).
    pub l_y: f64,
    /// Unbraced length for buckling about local z (m).
    pub l_z: f64,
}

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

/// Result of a single member design check. All ratios are demand/capacity.
#[derive(Debug, Clone, Copy)]
pub struct MemberDesignCheck {
    /// Member index.
    pub member_idx: usize,
    /// Design code used.
    pub code: DesignCode,

    /// Tension demand (N, ≥ 0).
    pub n_tension: f64,
    /// Compression demand (N, ≥ 0).
    pub n_compression: f64,
    /// Absolute bending demand about local y (N·m).
    pub m_y: f64,
    /// Absolute bending demand about local z (N·m).
    pub m_z: f64,
    /// Absolute shear demand along local y (N).
    pub v_y: f64,
    /// Absolute shear demand along local z (N).
    pub v_z: f64,

    /// Design tension resistance (N).
    pub phi_pn_tension: f64,
    /// Design compression resistance (governing axis) (N).
    pub phi_pn_compression: f64,
    /// Design flexural resistance about local y (N·m).
    pub phi_mn_y: f64,
    /// Design flexural resistance about local z (N·m).
    pub phi_mn_z: f64,
    /// Design shear resistance along local y (N).
    pub phi_vn_y: f64,
    /// Design shear resistance along local z (N).
    pub phi_vn_z: f64,

    /// Governing axial ratio (max of tension/compression).
    pub axial_ratio: f64,
    /// Bending ratio about local y.
    pub moment_y_ratio: f64,
    /// Bending ratio about local z.
    pub moment_z_ratio: f64,
    /// Shear ratio (max of the two axes).
    pub shear_ratio: f64,
    /// Combined axial + biaxial bending interaction ratio.
    pub interaction_ratio: f64,
    /// Governing (largest) ratio among all checks.
    pub governing_ratio: f64,
    /// `true` if `governing_ratio ≤ 1`.
    pub passed: bool,
}

/// Report for a full set of member checks.
#[derive(Debug, Clone)]
pub struct SteelDesignReport {
    /// Per-member checks, in the order of the supplied specs.
    pub checks: Vec<MemberDesignCheck>,
}

impl SteelDesignReport {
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
    pub fn governing(&self) -> Option<&MemberDesignCheck> {
        self.checks
            .iter()
            .max_by(|a, b| a.governing_ratio.total_cmp(&b.governing_ratio))
    }
}

// ---------------------------------------------------------------------------
// AISC 360 LRFD resistance factors
// ---------------------------------------------------------------------------

const PHI_C: f64 = 0.90;
const PHI_T: f64 = 0.90;
const PHI_B: f64 = 0.90;
const PHI_V: f64 = 1.00;

// ---------------------------------------------------------------------------
// Force extraction
// ---------------------------------------------------------------------------

struct MemberForces {
    n_tension: f64,
    n_compression: f64,
    m_y: f64,
    m_z: f64,
    v_y: f64,
    v_z: f64,
}

impl MemberForces {
    /// Extract governing demands from the local 12-component end-force vector.
    ///
    /// `[i] = (Fx, Fy, Fz, Mx, My, Mz)`, `[j] = …`. Axial is tension positive.
    fn from_end_forces(f: &[f64; 12]) -> Self {
        let n_i = -f[0];
        let n_j = f[6];
        Self {
            n_tension: n_i.max(n_j).max(0.0),
            n_compression: (-n_i).max(-n_j).max(0.0),
            m_y: f[4].abs().max(f[10].abs()),
            m_z: f[5].abs().max(f[11].abs()),
            v_y: f[1].abs().max(f[7].abs()),
            v_z: f[2].abs().max(f[8].abs()),
        }
    }
}

// ---------------------------------------------------------------------------
// Compression stability factors
// ---------------------------------------------------------------------------

/// AISC 360 E3 (LRFD) design compression strength for a single axis.
fn aisc_compression(section: &SteelSection, material: &SteelMaterial, kl_r: f64) -> f64 {
    let fy = material.fy();
    let e = material.e();
    let fe = std::f64::consts::PI.powi(2) * e / (kl_r * kl_r);
    let limit = 4.71 * (e / fy).sqrt();
    let fcr = if kl_r <= limit {
        0.658_f64.powf(fy / fe) * fy
    } else {
        0.877 * fe
    };
    PHI_C * fcr * section.area()
}

/// GB 50017 class-b column stability factor φ for a normalised slenderness
/// `λ̄ = (KL/r)/π · √(fy/E)`.
///
/// Returns `1.0` for non-positive or non-finite input (no reduction).
pub fn gb_phi(lambda_n: f64) -> f64 {
    const A1: f64 = 0.65;
    const A2: f64 = 0.965;
    const A3: f64 = 0.300;
    if !lambda_n.is_finite() || lambda_n <= 0.0 {
        return 1.0;
    }
    if lambda_n <= 0.215 {
        1.0 - A1 * lambda_n * lambda_n
    } else {
        let t = A2 + A3 * lambda_n + lambda_n * lambda_n;
        let disc = (t * t - 4.0 * lambda_n * lambda_n).max(0.0);
        (t - disc.sqrt()) / (2.0 * lambda_n * lambda_n)
    }
}

fn gb_compression(section: &SteelSection, material: &SteelMaterial, kl_r: f64) -> f64 {
    let fy = material.fy();
    let e = material.e();
    let lambda_n = kl_r / std::f64::consts::PI * (fy / e).sqrt();
    gb_phi(lambda_n) * section.area() * fy
}

fn compression_resistance(
    code: DesignCode,
    section: &SteelSection,
    material: &SteelMaterial,
    kl_ry: f64,
    kl_rz: f64,
) -> f64 {
    match code {
        DesignCode::Aisc360Lrfd => aisc_compression(section, material, kl_ry)
            .min(aisc_compression(section, material, kl_rz)),
        DesignCode::Gb50017 => {
            gb_compression(section, material, kl_ry).min(gb_compression(section, material, kl_rz))
        }
    }
}

// ---------------------------------------------------------------------------
// Flexure and shear resistances
// ---------------------------------------------------------------------------

fn flexural_resistance(
    code: DesignCode,
    section: &SteelSection,
    material: &SteelMaterial,
) -> (f64, f64) {
    let fy = material.fy();
    match code {
        DesignCode::Aisc360Lrfd => {
            let mn_y = match (section.slenderness(), section.zy()) {
                (SectionSlenderness::Compact, Some(z)) => fy * z,
                _ => fy * section.sy(),
            };
            let mn_z = match (section.slenderness(), section.zz()) {
                (SectionSlenderness::Compact, Some(z)) => fy * z,
                _ => fy * section.sz(),
            };
            (PHI_B * mn_y, PHI_B * mn_z)
        }
        DesignCode::Gb50017 => {
            // Elastic section modulus with plastic-adaptation factor 1.0.
            (section.sy() * fy, section.sz() * fy)
        }
    }
}

fn shear_resistance(
    code: DesignCode,
    section: &SteelSection,
    material: &SteelMaterial,
) -> (f64, f64) {
    let fy = material.fy();
    match code {
        DesignCode::Aisc360Lrfd => (
            PHI_V * 0.6 * fy * section.shear_area_y,
            PHI_V * 0.6 * fy * section.shear_area_z,
        ),
        DesignCode::Gb50017 => {
            let fv = fy / 3.0_f64.sqrt();
            (fv * section.shear_area_y, fv * section.shear_area_z)
        }
    }
}

// ---------------------------------------------------------------------------
// Interaction
// ---------------------------------------------------------------------------

fn interaction_ratio(
    code: DesignCode,
    axial: f64,
    axial_capacity: f64,
    m_y_ratio: f64,
    m_z_ratio: f64,
) -> f64 {
    let pr_pc = if axial_capacity > 0.0 {
        axial / axial_capacity
    } else {
        0.0
    };
    match code {
        DesignCode::Aisc360Lrfd => {
            if pr_pc >= 0.2 {
                pr_pc + 8.0 / 9.0 * (m_y_ratio + m_z_ratio)
            } else {
                pr_pc / 2.0 + m_y_ratio + m_z_ratio
            }
        }
        DesignCode::Gb50017 => pr_pc + m_y_ratio + m_z_ratio,
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

/// Run steel member design checks for a solved 3-D frame.
///
/// # Errors
///
/// [`FemError::InvalidMember`] if a spec references an out-of-bounds member;
/// [`FemError::InvalidInput`] for non-finite effective-length factors or
/// lengths.
pub fn check_steel_members(
    model: &FrameModel3D,
    result: &FrameAnalysisResult3D,
    specs: &[MemberDesignSpec],
) -> Result<SteelDesignReport, FemError> {
    let mut checks = Vec::with_capacity(specs.len());
    for spec in specs {
        if spec.member_idx >= model.n_members() {
            return Err(FemError::InvalidMember(format!(
                "design spec references member {} out of bounds (max {})",
                spec.member_idx,
                model.n_members().saturating_sub(1)
            )));
        }
        for (label, v) in [
            ("k_y", spec.k_y),
            ("k_z", spec.k_z),
            ("l_y", spec.l_y),
            ("l_z", spec.l_z),
        ] {
            if !v.is_finite() || v <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "design {label} must be finite and positive, got {v}"
                )));
            }
        }
        checks.push(check_member(spec, result)?);
    }
    Ok(SteelDesignReport { checks })
}

fn check_member(
    spec: &MemberDesignSpec,
    result: &FrameAnalysisResult3D,
) -> Result<MemberDesignCheck, FemError> {
    let f = result.member_end_forces(spec.member_idx)?;
    let forces = MemberForces::from_end_forces(f);
    let section = &spec.section;
    let material = &spec.material;

    // Resistances.
    let phi_pn_tension = match spec.code {
        DesignCode::Aisc360Lrfd => PHI_T * material.fy() * section.area(),
        DesignCode::Gb50017 => material.fy() * section.area(),
    };

    let kl_ry = spec.k_y * spec.l_y / section.ry();
    let kl_rz = spec.k_z * spec.l_z / section.rz();
    let phi_pn_compression = compression_resistance(spec.code, section, material, kl_ry, kl_rz);

    let (phi_mn_y, phi_mn_z) = flexural_resistance(spec.code, section, material);
    let (phi_vn_y, phi_vn_z) = shear_resistance(spec.code, section, material);

    // Ratios.
    let tension_ratio = forces.n_tension / phi_pn_tension;
    let compression_ratio = forces.n_compression / phi_pn_compression;
    let axial_ratio = tension_ratio.max(compression_ratio);
    let moment_y_ratio = forces.m_y / phi_mn_y;
    let moment_z_ratio = forces.m_z / phi_mn_z;
    let shear_y_ratio = forces.v_y / phi_vn_y;
    let shear_z_ratio = forces.v_z / phi_vn_z;
    let shear_ratio = shear_y_ratio.max(shear_z_ratio);

    // Interaction uses the governing axial direction.
    let (axial, axial_capacity) = if forces.n_compression >= forces.n_tension {
        (forces.n_compression, phi_pn_compression)
    } else {
        (forces.n_tension, phi_pn_tension)
    };
    let interaction_ratio = interaction_ratio(
        spec.code,
        axial,
        axial_capacity,
        moment_y_ratio,
        moment_z_ratio,
    );

    let governing_ratio = axial_ratio
        .max(moment_y_ratio)
        .max(moment_z_ratio)
        .max(shear_ratio)
        .max(interaction_ratio);

    Ok(MemberDesignCheck {
        member_idx: spec.member_idx,
        code: spec.code,
        n_tension: forces.n_tension,
        n_compression: forces.n_compression,
        m_y: forces.m_y,
        m_z: forces.m_z,
        v_y: forces.v_y,
        v_z: forces.v_z,
        phi_pn_tension,
        phi_pn_compression,
        phi_mn_y,
        phi_mn_z,
        phi_vn_y,
        phi_vn_z,
        axial_ratio,
        moment_y_ratio,
        moment_z_ratio,
        shear_ratio,
        interaction_ratio,
        governing_ratio,
        passed: governing_ratio <= 1.0,
    })
}
