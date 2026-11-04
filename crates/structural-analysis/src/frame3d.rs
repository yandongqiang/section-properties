//! 3D frame element foundation — Euler–Bernoulli formulation.
//!
//! This module provides the element-level foundation for 3D frame analysis:
//! section/material parameters, element geometry with orientation, the 12×12
//! local elastic stiffness matrix, and the local-to-global coordinate
//! transformation.
//!
//! **No global assembly, solver, boundary conditions, load cases, or result
//! recovery is implemented here.** Those belong to later phases (134+).
//!
//! # Mathematical model
//!
//! A conventional linear-elastic 3D Euler–Bernoulli frame element with 6 DOF
//! per node: `[u, v, w, rx, ry, rz]` (3 translations + 3 rotations). The
//! element has 12 DOF total.
//!
//! The local stiffness combines four independent actions:
//!
//! - **Axial** (`EA/L`): 2×2 block coupling `u_i`, `u_j`.
//! - **Torsion** (`GJ/L`): 2×2 block coupling `rx_i`, `rx_j`.
//! - **Bending about local z** (`EIz`): couples `v` and `rz` (bending in the
//!   local x-y plane).
//! - **Bending about local y** (`EIy`): couples `w` and `ry` (bending in the
//!   local x-z plane).
//!
//! Shear deformation (Timoshenko) is **not** included. The formulation is
//! pure Euler–Bernoulli (thin beam, plane sections remain plane and
//! perpendicular to the axis).
//!
//! # Local DOF ordering
//!
//! ```text
//! [u_i, v_i, w_i, rx_i, ry_i, rz_i, u_j, v_j, w_j, rx_j, ry_j, rz_j]
//!    0    1    2     3     4     5    6    7    8     9    10    11
//! ```
//!
//! - `u` — axial displacement (along local x).
//! - `v` — transverse displacement along local y.
//! - `w` — transverse displacement along local z.
//! - `rx` — rotation about local x (torsion).
//! - `ry` — rotation about local y (bending in x-z plane).
//! - `rz` — rotation about local z (bending in x-y plane).
//!
//! # Local-axis convention
//!
//! 1. **Local x** runs from `node_i` to `node_j`: `x̂ = (p_j − p_i) / L`.
//! 2. A caller-provided **reference vector** `ref` defines the roll
//!    orientation. It must not be parallel (or nearly parallel) to the
//!    member axis.
//! 3. **Local z** = `(x̂ × ref) / |x̂ × ref|`.
//! 4. **Local y** = `ẑ × x̂`.
//!
//! The resulting `(x̂, ŷ, ẑ)` triple is right-handed and orthonormal.
//! The reference vector is typically global Z (or global Y for vertical
//! members), but any non-parallel vector is accepted.
//!
//! # Transformation convention
//!
//! The 12×12 transformation matrix `T` maps **global** element DOFs to
//! **local** element DOFs:
//!
//! ```text
//! u_local = T · u_global
//! ```
//!
//! `T` is block-diagonal with four copies of the 3×3 direction cosine matrix
//! `R` (rows = local axes in global coordinates). The global stiffness is
//! obtained by congruence:
//!
//! ```text
//! K_global = Tᵀ · K_local · T
//! ```
//!
//! # Stiffness matrix reference
//!
//! The local stiffness matrix follows the standard 3D Euler–Bernoulli frame
//! element formulation as given in:
//!
//! - Bathe, K.-J. *Finite Element Procedures*, 2nd ed. (2014), §5.6.
//! - Cook, R.D., Malkus, D.S., Plesha, M.E. *Concepts and Applications of
//!   Finite Element Analysis*, 4th ed. (2002), §4.3.
//! - Logan, D.L. *A First Course in the Finite Element Method*, 4th ed.
//!   (2007), §5.6.
//!
//! The sign convention for bending about y (x-z plane) has **opposite**
//! coupling signs compared to bending about z (x-y plane), because the
//! right-hand rule gives `θy = −dw/dx` whereas `θz = +dv/dx`.
//!
//! # Torsion constant semantics
//!
//! `J` is the **Saint-Venant torsional constant**, *not* the polar second
//! moment of area (`I_p = I_y + I_z`). For circular cross-sections they
//! coincide; for non-circular sections (I-sections, rectangles, etc.) `J`
//! differs significantly and must be obtained from a torsion analysis (e.g.
//! `WarpingProperties.j` in `section-properties`). Do not silently substitute
//! `I_p` for `J`.
//!
//! # Units
//!
//! All quantities use a consistent unit system supplied by the caller. No
//! implicit unit conversion is performed. Typical SI: `E`, `G` in Pa;
//! `A` in m²; `Iy`, `Iz`, `J` in m⁴; coordinates in m.
//!
//! # API invariants and validation (Phase 136)
//!
//! All structural types (`FrameSection3D`, `FrameElement3D`, `FrameNode3D`,
//! `FrameModel3D`) encapsulate their fields as **private**. External code
//! reads values through getter methods (`E()`, `G()`, `area()`, …) and
//! modifies them through validated setters (`set_E()`, `set_G()`, …) that
//! enforce the same constraints as the constructor. This prevents
//! post-construction mutation to NaN, infinity, or non-positive values.
//!
//! ## Numerical robustness
//!
//! - `local_stiffness` validates coordinate finiteness **before** computing
//!   the element length, so NaN coordinates cannot bypass the `L > 0` check
//!   (because `NaN <= 0.0` is `false` in IEEE 754).
//! - Element length and axis norms use `f64::hypot` for improved numerical
//!   stability against intermediate overflow/underflow.
//! - Every entry of the local stiffness matrix is checked for finiteness
//!   before returning.
//!
//! ## Constraint semantics
//!
//! `fix_dof` detects duplicate constraints on the same DOF:
//! - Re-fixing the same DOF to the **same** value is a no-op (idempotent).
//! - Re-fixing to a **different** value returns [`FemError::InvalidInput`].
//!
//! ## Solver-boundary re-validation
//!
//! `FrameAnalysisResult3D::from_model` re-validates all model data at the
//! solver boundary: node coordinates, nodal-load indices and values, fixed-DOF
//! indices and values, section parameters, and member-load equivalent forces.
//! This provides defense-in-depth against any future code path that might
//! bypass the encapsulated validation.

#![allow(non_snake_case)]

use crate::beam_fem::FemError;
use crate::connector::{SpringStiffness, spring_global_stiffness, spring_local_force};
use crate::dofmap::{DofMap, FULL_NODE_DOFS, NodeDofSet, TRANSLATIONS_ONLY_NODE_DOFS};
use crate::loadcase3d::{
    FrameCaseResult3D, FrameCaseSet3D, FrameCombinationResult3D, FrameLoadCase3D,
    FrameLoadCombination3D,
};
use crate::shell::{self, ShellElement, ShellElementStress, ShellMaterial};
use crate::solid::{self, SolidElement, SolidElementStress, SolidMaterial};
use section_properties::fea::{
    SparseMatrix,
    solver::{LinearSolver, SolverRegistry, SolverSelection},
};

// ---------------------------------------------------------------------------
// Section / material parameters
// ---------------------------------------------------------------------------

/// Section and material parameters for a 3D Euler–Bernoulli frame element.
///
/// Combines Young's modulus `E`, shear modulus `G`, and the four geometric
/// section properties needed for the 12×12 local stiffness: area `A`,
/// second moments `Iy` and `Iz`, and the Saint-Venant torsional constant `J`.
///
/// # Validation
///
/// All six stiffness scalars must be finite and strictly positive. The
/// constructor rejects zero, negative, NaN, or infinite values. Fields are
/// private; use the getter methods (`E()`, `G()`, `area()`, `iy()`, `iz()`,
/// `j()`) to read and the validated setters (`set_E()`, …) to modify.
///
/// An optional coefficient of thermal expansion `alpha` (1/K) defaults to
/// `0.0` and is only used by [`FrameMemberLoad::Temperature`] loads; set it
/// with [`FrameSection3D::with_alpha`] or [`FrameSection3D::set_alpha`].
///
/// # Euler–Bernoulli assumptions
///
/// This type does **not** include shear areas (`Ay`, `Az`); transverse shear
/// deformation is excluded. The formulation is pure Euler–Bernoulli (thin
/// beam theory). Timoshenko shear deformation is a future enhancement.
///
/// # Torsion constant
///
/// `j` is the Saint-Venant torsional constant, *not* the polar second moment
/// of area. For non-circular sections, use the value from a torsion analysis
/// (e.g. `WarpingProperties.j`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameSection3D {
    E: f64,
    G: f64,
    area: f64,
    iy: f64,
    iz: f64,
    j: f64,
    alpha: f64,
}

impl FrameSection3D {
    /// Create a validated 3D frame section.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if any parameter is non-finite or
    /// non-positive.
    pub fn new(E: f64, G: f64, area: f64, iy: f64, iz: f64, j: f64) -> Result<Self, FemError> {
        Self::validate_params(E, G, area, iy, iz, j)?;
        Ok(Self {
            E,
            G,
            area,
            iy,
            iz,
            j,
            alpha: 0.0,
        })
    }

    fn validate_params(
        E: f64,
        G: f64,
        area: f64,
        iy: f64,
        iz: f64,
        j: f64,
    ) -> Result<(), FemError> {
        for (label, val) in [
            ("Young's modulus E", E),
            ("shear modulus G", G),
            ("cross-sectional area A", area),
            ("second moment Iy", iy),
            ("second moment Iz", iz),
            ("torsional constant J", j),
        ] {
            if !val.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be finite, got {val}"
                )));
            }
            if val <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "{label} must be positive, got {val}"
                )));
            }
        }
        Ok(())
    }

    /// Re-validate all parameters (solver-boundary defense).
    pub(crate) fn validate(&self) -> Result<(), FemError> {
        Self::validate_params(self.E, self.G, self.area, self.iy, self.iz, self.j)?;
        Self::validate_alpha(self.alpha)
    }

    fn validate_alpha(alpha: f64) -> Result<(), FemError> {
        if !alpha.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "coefficient of thermal expansion must be finite, got {alpha}"
            )));
        }
        if alpha < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "coefficient of thermal expansion must be non-negative, got {alpha}"
            )));
        }
        Ok(())
    }

    /// Young's modulus `E`.
    pub fn E(&self) -> f64 {
        self.E
    }
    /// Shear modulus `G`.
    pub fn G(&self) -> f64 {
        self.G
    }
    /// Cross-sectional area `A`.
    pub fn area(&self) -> f64 {
        self.area
    }
    /// Second moment of area about local y `Iy`.
    pub fn iy(&self) -> f64 {
        self.iy
    }
    /// Second moment of area about local z `Iz`.
    pub fn iz(&self) -> f64 {
        self.iz
    }
    /// Saint-Venant torsional constant `J`.
    pub fn j(&self) -> f64 {
        self.j
    }
    /// Coefficient of thermal expansion `α` (1/K), used by temperature loads.
    pub fn alpha(&self) -> f64 {
        self.alpha
    }

    /// Set the coefficient of thermal expansion `α` (1/K) with validation.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `alpha` is non-finite or negative.
    pub fn with_alpha(mut self, alpha: f64) -> Result<Self, FemError> {
        Self::validate_alpha(alpha)?;
        self.alpha = alpha;
        Ok(self)
    }

    /// Set the coefficient of thermal expansion `α` (1/K) with validation.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `alpha` is non-finite or negative.
    pub fn set_alpha(&mut self, alpha: f64) -> Result<(), FemError> {
        Self::validate_alpha(alpha)?;
        self.alpha = alpha;
        Ok(())
    }

    /// Set Young's modulus with validation.
    pub fn set_E(&mut self, E: f64) -> Result<(), FemError> {
        Self::validate_params(E, self.G, self.area, self.iy, self.iz, self.j)?;
        self.E = E;
        Ok(())
    }
    /// Set shear modulus with validation.
    pub fn set_G(&mut self, G: f64) -> Result<(), FemError> {
        Self::validate_params(self.E, G, self.area, self.iy, self.iz, self.j)?;
        self.G = G;
        Ok(())
    }
    /// Set cross-sectional area with validation.
    pub fn set_area(&mut self, area: f64) -> Result<(), FemError> {
        Self::validate_params(self.E, self.G, area, self.iy, self.iz, self.j)?;
        self.area = area;
        Ok(())
    }
    /// Set `Iy` with validation.
    pub fn set_iy(&mut self, iy: f64) -> Result<(), FemError> {
        Self::validate_params(self.E, self.G, self.area, iy, self.iz, self.j)?;
        self.iy = iy;
        Ok(())
    }
    /// Set `Iz` with validation.
    pub fn set_iz(&mut self, iz: f64) -> Result<(), FemError> {
        Self::validate_params(self.E, self.G, self.area, self.iy, iz, self.j)?;
        self.iz = iz;
        Ok(())
    }
    /// Set `J` with validation.
    pub fn set_j(&mut self, j: f64) -> Result<(), FemError> {
        Self::validate_params(self.E, self.G, self.area, self.iy, self.iz, j)?;
        self.j = j;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Element
// ---------------------------------------------------------------------------

/// Tolerance for detecting near-parallel orientation vectors.
///
/// The check is on `sin(angle)` between the member axis and the reference
/// vector, which is dimensionless and therefore scale-aware. A value of
/// `1e-8` corresponds to an angle of approximately `5.7 × 10⁻⁷` radians
/// (~0.00003°), well below any practically meaningful orientation.
const PARALLEL_TOL: f64 = 1e-8;

/// A 3D Euler–Bernoulli frame element (12 DOF).
///
/// Stores node indices, section/material parameters, and a reference vector
/// for local-axis orientation. Coordinates are supplied to methods (not
/// stored), following the same pattern as [`crate::beam_fem::BeamElement`]
/// and [`crate::truss3d::TrussElement3D`].
///
/// # Local axes
///
/// See the [module-level documentation](crate::frame3d) for the full
/// convention. In brief:
///
/// 1. Local x = `(p_j − p_i) / L`.
/// 2. Local z = `(x̂ × ref) / |x̂ × ref|`.
/// 3. Local y = `ẑ × x̂`.
///
/// The reference vector must not be parallel (or nearly parallel) to the
/// member axis.
///
/// Fields are private; use getter methods (`node_i()`, `node_j()`,
/// `section()`, `ref_vec()`, `releases()`) to read.
#[derive(Debug, Clone)]
pub struct FrameElement3D {
    node_i: usize,
    node_j: usize,
    section: FrameSection3D,
    /// Optional end-j section for tapered (non-prismatic) members.
    ///
    /// When `None` the member is uniform (constant `section` along its
    /// length) and the analytical stiffness formula is used.  When `Some`,
    /// section properties are linearly interpolated between `section` (at
    /// node i) and `section_j` (at node j), and the stiffness is computed
    /// by 3-point Gauss–Legendre quadrature.
    section_j: Option<FrameSection3D>,
    ref_vec: [f64; 3],
    releases: EndReleases3D,
    offsets: RigidEndOffsets3D,
}

/// Rigid end offsets for a 3-D frame element, in local member coordinates.
///
/// `start` is the offset vector from node `i` to the flexible-end `i'`;
/// `end` is the offset vector from node `j` to the flexible-end `j'`.
/// The region between the node and the flexible end is perfectly rigid
/// (a "rigid zone").  Components are `[local x, local y, local z]` in
/// metres.
///
/// When both offsets are zero the element behaves identically to one
/// without offsets.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RigidEndOffsets3D {
    /// Offset at the start (i) end, `[local x, local y, local z]` in metres.
    pub start: [f64; 3],
    /// Offset at the end (j) end, `[local x, local y, local z]` in metres.
    pub end: [f64; 3],
}

impl RigidEndOffsets3D {
    /// No offset — flexible ends coincide with the nodes (default).
    pub const fn zero() -> Self {
        Self {
            start: [0.0, 0.0, 0.0],
            end: [0.0, 0.0, 0.0],
        }
    }

    /// Whether both ends have zero offset.
    pub fn is_zero(&self) -> bool {
        self.start.iter().all(|v| *v == 0.0) && self.end.iter().all(|v| *v == 0.0)
    }
}

/// End releases for a 3-D frame element.
///
/// A released DOF transmits **no force/moment** at that end — a pin or sliding
/// hinge.  Both rotational (`rx, ry, rz`) and translational (`ux, uy, uz`)
/// DOFs can be released at each end.
///
/// Releases are applied by **static condensation** of the element local
/// stiffness matrix (see [`FrameElement3D::stiffness_with_releases`]): the
/// released local DOFs are condensed out *before* the transformation to
/// global coordinates, so the global system keeps every node DOF (a hinge
/// end's rotation/translation stays elastic and is shared with the other
/// members at that node).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EndReleases3D {
    /// Release translation along local x (axial) at `node_i`.
    pub start_ux: bool,
    /// Release translation along local y at `node_i`.
    pub start_uy: bool,
    /// Release translation along local z at `node_i`.
    pub start_uz: bool,
    /// Release rotation about local x (torsion) at `node_i`.
    pub start_rx: bool,
    /// Release rotation about local y at `node_i`.
    pub start_ry: bool,
    /// Release rotation about local z at `node_i`.
    pub start_rz: bool,
    /// Release translation along local x (axial) at `node_j`.
    pub end_ux: bool,
    /// Release translation along local y at `node_j`.
    pub end_uy: bool,
    /// Release translation along local z at `node_j`.
    pub end_uz: bool,
    /// Release rotation about local x (torsion) at `node_j`.
    pub end_rx: bool,
    /// Release rotation about local y at `node_j`.
    pub end_ry: bool,
    /// Release rotation about local z at `node_j`.
    pub end_rz: bool,
}

impl EndReleases3D {
    /// No release — fully rigid member-end connections (default).
    pub const fn none() -> Self {
        Self {
            start_ux: false,
            start_uy: false,
            start_uz: false,
            start_rx: false,
            start_ry: false,
            start_rz: false,
            end_ux: false,
            end_uy: false,
            end_uz: false,
            end_rx: false,
            end_ry: false,
            end_rz: false,
        }
    }

    /// Pin `node_i`: release all three rotations at the start end.
    pub const fn start_pin() -> Self {
        Self {
            start_rx: true,
            start_ry: true,
            start_rz: true,
            ..Self::none()
        }
    }

    /// Pin `node_j`: release all three rotations at the end end.
    pub const fn end_pin() -> Self {
        Self {
            end_rx: true,
            end_ry: true,
            end_rz: true,
            ..Self::none()
        }
    }

    /// Pinned–pinned: release all three rotations at both ends.
    pub const fn both_pins() -> Self {
        Self {
            start_rx: true,
            start_ry: true,
            start_rz: true,
            end_rx: true,
            end_ry: true,
            end_rz: true,
            ..Self::none()
        }
    }

    /// Whether no DOF is released (the default, rigid connection).
    pub const fn is_empty(self) -> bool {
        !(self.start_ux
            || self.start_uy
            || self.start_uz
            || self.start_rx
            || self.start_ry
            || self.start_rz
            || self.end_ux
            || self.end_uy
            || self.end_uz
            || self.end_rx
            || self.end_ry
            || self.end_rz)
    }

    /// The 12 releases as `[ux_i, uy_i, uz_i, rx_i, ry_i, rz_i,
    /// ux_j, uy_j, uz_j, rx_j, ry_j, rz_j]` — matching the 12-DOF
    /// element local ordering.
    pub const fn array(self) -> [bool; 12] {
        [
            self.start_ux,
            self.start_uy,
            self.start_uz,
            self.start_rx,
            self.start_ry,
            self.start_rz,
            self.end_ux,
            self.end_uy,
            self.end_uz,
            self.end_rx,
            self.end_ry,
            self.end_rz,
        ]
    }

    /// Rebuild from the 12-element array form
    /// `[ux_i, uy_i, uz_i, rx_i, ry_i, rz_i, ux_j, uy_j, uz_j, rx_j, ry_j, rz_j]`.
    pub const fn from_array(a: [bool; 12]) -> Self {
        Self {
            start_ux: a[0],
            start_uy: a[1],
            start_uz: a[2],
            start_rx: a[3],
            start_ry: a[4],
            start_rz: a[5],
            end_ux: a[6],
            end_uy: a[7],
            end_uz: a[8],
            end_rx: a[9],
            end_ry: a[10],
            end_rz: a[11],
        }
    }

    /// Local DOF indices (of the 12-DOF element ordering) that are released.
    fn released_dofs(self) -> Vec<usize> {
        let mut r = Vec::new();
        let a = self.array();
        for (k, &on) in a.iter().enumerate() {
            if on {
                r.push(k);
            }
        }
        r
    }
}

// ---------------------------------------------------------------------------
// Element
// ---------------------------------------------------------------------------

impl FrameElement3D {
    /// Create a 3D frame element with rigid end connections (no releases).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if `node_i == node_j`.
    /// [`FemError::InvalidInput`] if `ref_vec` contains non-finite values or
    /// is a zero vector.
    pub fn new(
        node_i: usize,
        node_j: usize,
        section: FrameSection3D,
        ref_vec: [f64; 3],
    ) -> Result<Self, FemError> {
        Self::with_releases(node_i, node_j, section, ref_vec, EndReleases3D::none())
    }

    /// Create a 3D frame element with the given rotational end releases.
    ///
    /// See [`EndReleases3D`] for the release semantics; the releases are
    /// applied by static condensation inside every stiffness / load routine.
    pub fn with_releases(
        node_i: usize,
        node_j: usize,
        section: FrameSection3D,
        ref_vec: [f64; 3],
        releases: EndReleases3D,
    ) -> Result<Self, FemError> {
        if node_i == node_j {
            return Err(FemError::InvalidModel(
                "frame element cannot have same start and end node".to_string(),
            ));
        }
        if !ref_vec[0].is_finite() || !ref_vec[1].is_finite() || !ref_vec[2].is_finite() {
            return Err(FemError::InvalidInput(format!(
                "ref_vec must be finite, got [{}, {}, {}]",
                ref_vec[0], ref_vec[1], ref_vec[2]
            )));
        }
        let ref_norm = ref_vec[0].hypot(ref_vec[1]).hypot(ref_vec[2]);
        if ref_norm == 0.0 {
            return Err(FemError::InvalidInput(
                "ref_vec must be nonzero".to_string(),
            ));
        }
        Ok(Self {
            node_i,
            node_j,
            section,
            section_j: None,
            ref_vec,
            releases,
            offsets: RigidEndOffsets3D::zero(),
        })
    }

    /// Set the rigid end offsets for this element (builder pattern).
    pub fn with_offsets(mut self, offsets: RigidEndOffsets3D) -> Self {
        self.offsets = offsets;
        self
    }

    /// Set the end-j section for a tapered (non-prismatic) member (builder
    /// pattern).  `section` remains the start (i-end) section; properties are
    /// linearly interpolated along the length.
    pub fn with_tapered_section(mut self, section_j: FrameSection3D) -> Self {
        self.section_j = Some(section_j);
        self
    }

    /// The end-j section, or `None` for a uniform member.
    pub fn section_j(&self) -> Option<&FrameSection3D> {
        self.section_j.as_ref()
    }

    /// Whether this element has a tapered (non-uniform) section.
    pub fn is_tapered(&self) -> bool {
        self.section_j.is_some()
    }

    /// Set or clear the end-j section.
    pub fn set_tapered_section(&mut self, section_j: Option<FrameSection3D>) {
        self.section_j = section_j;
    }

    /// Start node index.
    pub fn node_i(&self) -> usize {
        self.node_i
    }
    /// End node index.
    pub fn node_j(&self) -> usize {
        self.node_j
    }
    /// Section parameters.
    pub fn section(&self) -> &FrameSection3D {
        &self.section
    }
    /// Reference vector (orientation).
    pub fn ref_vec(&self) -> [f64; 3] {
        self.ref_vec
    }
    /// Rotational end releases (default: none — rigid connection).
    pub fn releases(&self) -> EndReleases3D {
        self.releases
    }
    /// Replace the rotational end releases.
    pub fn set_releases(&mut self, releases: EndReleases3D) {
        self.releases = releases;
    }
    /// Rigid end offsets (default: zero — flexible ends at the nodes).
    pub fn offsets(&self) -> RigidEndOffsets3D {
        self.offsets
    }
    /// Replace the rigid end offsets.
    pub fn set_offsets(&mut self, offsets: RigidEndOffsets3D) {
        self.offsets = offsets;
    }

    /// Element length from node coordinates.
    pub fn length(&self, pi: (f64, f64, f64), pj: (f64, f64, f64)) -> f64 {
        let dx = pj.0 - pi.0;
        let dy = pj.1 - pi.1;
        let dz = pj.2 - pi.2;
        dx.hypot(dy).hypot(dz)
    }

    /// Compute the orthonormal local-axis triple `(x_hat, y_hat, z_hat)`.
    ///
    /// Each axis is a unit vector in global coordinates. The triple is
    /// right-handed: `x̂ × ŷ = ẑ`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any coordinate is non-finite.
    /// [`FemError::ZeroLengthMember`] if the element has zero length.
    /// [`FemError::InvalidInput`] if the reference vector is parallel (or
    /// nearly parallel) to the member axis.
    #[allow(clippy::type_complexity)]
    pub fn local_axes(
        &self,
        pi: (f64, f64, f64),
        pj: (f64, f64, f64),
    ) -> Result<([f64; 3], [f64; 3], [f64; 3]), FemError> {
        if !pi.0.is_finite() || !pi.1.is_finite() || !pi.2.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node i coordinates must be finite, got ({}, {}, {})",
                pi.0, pi.1, pi.2
            )));
        }
        if !pj.0.is_finite() || !pj.1.is_finite() || !pj.2.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node j coordinates must be finite, got ({}, {}, {})",
                pj.0, pj.1, pj.2
            )));
        }

        let L = self.length(pi, pj);
        if L <= 0.0 {
            return Err(FemError::ZeroLengthMember(format!(
                "element from ({}, {}, {}) to ({}, {}, {}) has zero length",
                pi.0, pi.1, pi.2, pj.0, pj.1, pj.2
            )));
        }

        // Local x-axis
        let x_hat = [(pj.0 - pi.0) / L, (pj.1 - pi.1) / L, (pj.2 - pi.2) / L];

        // Cross product x_hat × ref
        let cross = [
            x_hat[1] * self.ref_vec[2] - x_hat[2] * self.ref_vec[1],
            x_hat[2] * self.ref_vec[0] - x_hat[0] * self.ref_vec[2],
            x_hat[0] * self.ref_vec[1] - x_hat[1] * self.ref_vec[0],
        ];
        let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);

        let ref_norm = self.ref_vec[0]
            .hypot(self.ref_vec[1])
            .hypot(self.ref_vec[2]);

        // sin(angle) between x_hat and ref
        let sin_angle = cross_norm / ref_norm;
        if sin_angle < PARALLEL_TOL {
            return Err(FemError::InvalidInput(format!(
                "ref_vec is parallel (or nearly parallel) to member axis; \
                 sin(angle) = {sin_angle:.3e} < tolerance {PARALLEL_TOL:.3e}"
            )));
        }

        // Local z-axis
        let z_hat = [
            cross[0] / cross_norm,
            cross[1] / cross_norm,
            cross[2] / cross_norm,
        ];

        // Local y-axis = z_hat × x_hat
        let y_hat = [
            z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
            z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
            z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
        ];

        Ok((x_hat, y_hat, z_hat))
    }

    /// Compute the 12×12 local stiffness matrix in local coordinates.
    ///
    /// Local DOF ordering: `[u_i, v_i, w_i, rx_i, ry_i, rz_i,
    /// u_j, v_j, w_j, rx_j, ry_j, rz_j]`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any coordinate is non-finite.
    /// [`FemError::ZeroLengthMember`] if the element has zero length.
    /// [`FemError::InvalidInput`] if the reference vector is parallel to the
    /// member axis.
    pub fn local_stiffness(
        &self,
        pi: (f64, f64, f64),
        pj: (f64, f64, f64),
    ) -> Result<[[f64; 12]; 12], FemError> {
        if !pi.0.is_finite() || !pi.1.is_finite() || !pi.2.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node i coordinates must be finite, got ({}, {}, {})",
                pi.0, pi.1, pi.2
            )));
        }
        if !pj.0.is_finite() || !pj.1.is_finite() || !pj.2.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node j coordinates must be finite, got ({}, {}, {})",
                pj.0, pj.1, pj.2
            )));
        }

        let L = self.length(pi, pj);
        if L <= 0.0 {
            return Err(FemError::ZeroLengthMember(format!(
                "element from ({}, {}, {}) to ({}, {}, {}) has zero length",
                pi.0, pi.1, pi.2, pj.0, pj.1, pj.2
            )));
        }

        // Tapered (non-prismatic) member: use Gauss–Legendre quadrature.
        if let Some(sec_j) = self.section_j {
            return self.tapered_local_stiffness(L, sec_j);
        }

        let E = self.section.E;
        let G = self.section.G;
        let A = self.section.area;
        let Iy = self.section.iy;
        let Iz = self.section.iz;
        let J = self.section.j;

        let EA_L = E * A / L;
        let GJ_L = G * J / L;

        let EIy_L3 = E * Iy / L.powi(3);
        let EIy_L2 = E * Iy / L.powi(2);
        let EIy_L = E * Iy / L;

        let EIz_L3 = E * Iz / L.powi(3);
        let EIz_L2 = E * Iz / L.powi(2);
        let EIz_L = E * Iz / L;

        let mut k = [[0.0f64; 12]; 12];

        // --- Axial (EA/L): DOFs 0, 6 ---
        k[0][0] = EA_L;
        k[0][6] = -EA_L;
        k[6][0] = -EA_L;
        k[6][6] = EA_L;

        // --- Torsion (GJ/L): DOFs 3, 9 ---
        k[3][3] = GJ_L;
        k[3][9] = -GJ_L;
        k[9][3] = -GJ_L;
        k[9][9] = GJ_L;

        // --- Bending about local z (Iz, x-y plane): DOFs 1, 5, 7, 11 ---
        // Same signs as 2D beam (theta_z = +dv/dx)
        k[1][1] = 12.0 * EIz_L3;
        k[1][5] = 6.0 * EIz_L2;
        k[1][7] = -12.0 * EIz_L3;
        k[1][11] = 6.0 * EIz_L2;

        k[5][1] = 6.0 * EIz_L2;
        k[5][5] = 4.0 * EIz_L;
        k[5][7] = -6.0 * EIz_L2;
        k[5][11] = 2.0 * EIz_L;

        k[7][1] = -12.0 * EIz_L3;
        k[7][5] = -6.0 * EIz_L2;
        k[7][7] = 12.0 * EIz_L3;
        k[7][11] = -6.0 * EIz_L2;

        k[11][1] = 6.0 * EIz_L2;
        k[11][5] = 2.0 * EIz_L;
        k[11][7] = -6.0 * EIz_L2;
        k[11][11] = 4.0 * EIz_L;

        // --- Bending about local y (Iy, x-z plane): DOFs 2, 4, 8, 10 ---
        // Opposite coupling signs (theta_y = -dw/dx by right-hand rule)
        k[2][2] = 12.0 * EIy_L3;
        k[2][4] = -6.0 * EIy_L2;
        k[2][8] = -12.0 * EIy_L3;
        k[2][10] = -6.0 * EIy_L2;

        k[4][2] = -6.0 * EIy_L2;
        k[4][4] = 4.0 * EIy_L;
        k[4][8] = 6.0 * EIy_L2;
        k[4][10] = 2.0 * EIy_L;

        k[8][2] = -12.0 * EIy_L3;
        k[8][4] = 6.0 * EIy_L2;
        k[8][8] = 12.0 * EIy_L3;
        k[8][10] = 6.0 * EIy_L2;

        k[10][2] = -6.0 * EIy_L2;
        k[10][4] = 2.0 * EIy_L;
        k[10][8] = 6.0 * EIy_L2;
        k[10][10] = 4.0 * EIy_L;

        for i in 0..12 {
            for j in 0..12 {
                if !k[i][j].is_finite() {
                    return Err(FemError::InvalidInput(format!(
                        "stiffness matrix entry [{i}][{j}] is non-finite: {} \
                         (E={E}, G={G}, A={A}, Iy={Iy}, Iz={Iz}, J={J}, L={L})",
                        k[i][j]
                    )));
                }
            }
        }

        Ok(k)
    }

    /// Tapered (non-prismatic) 12×12 local stiffness via Gauss–Legendre
    /// quadrature.
    ///
    /// Section stiffness products (EA, GJ, EIy, EIz) are linearly
    /// interpolated between `self.section` (node i, ξ=0) and `sec_j`
    /// (node j, ξ=1).  Axial and torsional terms use the exact
    /// trapezoidal value (linear integrand → arithmetic mean).  Bending
    /// terms use 3-point Gauss–Legendre on [0,1], which is exact for the
    /// cubic polynomial arising from (linear EI) × (linear N'') ×
    /// (linear N'').
    ///
    /// When `sec_j` equals `self.section` the result is bit-identical to
    /// the analytical formula (up to floating-point rounding).
    fn tapered_local_stiffness(
        &self,
        L: f64,
        sec_j: FrameSection3D,
    ) -> Result<[[f64; 12]; 12], FemError> {
        let sec_i = self.section;

        let ea_i = sec_i.E * sec_i.area;
        let ea_j = sec_j.E * sec_j.area;
        let gj_i = sec_i.G * sec_i.j;
        let gj_j = sec_j.G * sec_j.j;
        let eiy_i = sec_i.E * sec_i.iy;
        let eiy_j = sec_j.E * sec_j.iy;
        let eiz_i = sec_i.E * sec_i.iz;
        let eiz_j = sec_j.E * sec_j.iz;

        let mut k = [[0.0f64; 12]; 12];

        // --- Axial (DOFs 0, 6): exact trapezoidal ---
        let ea_avg = 0.5 * (ea_i + ea_j);
        k[0][0] = ea_avg / L;
        k[0][6] = -ea_avg / L;
        k[6][0] = -ea_avg / L;
        k[6][6] = ea_avg / L;

        // --- Torsion (DOFs 3, 9): exact trapezoidal ---
        let gj_avg = 0.5 * (gj_i + gj_j);
        k[3][3] = gj_avg / L;
        k[3][9] = -gj_avg / L;
        k[9][3] = -gj_avg / L;
        k[9][9] = gj_avg / L;

        // --- Bending: 3-point Gauss–Legendre on [0,1] ---
        let sqrt_3_5 = (3.0_f64 / 5.0_f64).sqrt();
        let gps = [
            0.5 * (1.0 - sqrt_3_5),
            0.5,
            0.5 * (1.0 + sqrt_3_5),
        ];
        let wts = [5.0 / 18.0, 4.0 / 9.0, 5.0 / 18.0];

        let l2 = L * L;

        // Hermite shape-function second derivatives w.r.t. x (ξ = x/L).
        let n2dd = |xi: f64| -> [f64; 4] {
            [
                (-6.0 + 12.0 * xi) / l2,
                (-4.0 + 6.0 * xi) / L,
                (6.0 - 12.0 * xi) / l2,
                (-2.0 + 6.0 * xi) / L,
            ]
        };

        // 4×4 bending base matrix: M[a][b] = L·∫₀¹ EI(ξ)·Na''·Nb'' dξ
        let bending = |ei_i: f64, ei_j: f64| -> [[f64; 4]; 4] {
            let mut m = [[0.0f64; 4]; 4];
            for g in 0..3usize {
                let xi = gps[g];
                let w = wts[g];
                let ei = ei_i + (ei_j - ei_i) * xi;
                let dd = n2dd(xi);
                for a in 0..4usize {
                    for b in 0..4usize {
                        m[a][b] += w * ei * dd[a] * dd[b];
                    }
                }
            }
            for a in 0..4usize {
                for b in 0..4usize {
                    m[a][b] *= L;
                }
            }
            m
        };

        // Bending about local z (Iz, x-y plane): DOFs 1, 5, 7, 11
        // θz = +dv/dx → signs [+, +, +, +]
        let mz = bending(eiz_i, eiz_j);
        let dofs_z = [1usize, 5, 7, 11];
        let signs_z = [1.0, 1.0, 1.0, 1.0];
        for a in 0..4usize {
            for b in 0..4usize {
                k[dofs_z[a]][dofs_z[b]] = signs_z[a] * signs_z[b] * mz[a][b];
            }
        }

        // Bending about local y (Iy, x-z plane): DOFs 2, 4, 8, 10
        // θy = -dw/dx → signs [+, -, +, -]
        let my = bending(eiy_i, eiy_j);
        let dofs_y = [2usize, 4, 8, 10];
        let signs_y = [1.0, -1.0, 1.0, -1.0];
        for a in 0..4usize {
            for b in 0..4usize {
                k[dofs_y[a]][dofs_y[b]] = signs_y[a] * signs_y[b] * my[a][b];
            }
        }

        for i in 0..12usize {
            for j in 0..12usize {
                if !k[i][j].is_finite() {
                    return Err(FemError::InvalidInput(format!(
                        "tapered stiffness matrix entry [{i}][{j}] is non-finite: \
                         {} (L={L})",
                        k[i][j]
                    )));
                }
            }
        }

        Ok(k)
    }

    // ── End releases (static condensation) ─────────────────────────────

    /// Static-condense the released local DOFs out of a 12×12 matrix.
    ///
    /// With `K` partitioned into retained (c) and released (r) blocks
    ///
    /// ```text
    /// K = [ K_cc  K_cr ]
    ///     [ K_rc  K_rr ]
    /// ```
    ///
    /// the returned matrix is `K_cc − K_cr·K_rr⁻¹·K_rc` in the retained
    /// block and **zero** in the released rows/columns, so the assembly step
    /// (which skips zero entries) naturally drops them.  Returns `k`
    /// unchanged when nothing is released.
    fn condense_matrix(&self, k: [[f64; 12]; 12]) -> [[f64; 12]; 12] {
        let released = self.releases.released_dofs();
        if released.is_empty() {
            return k;
        }
        let mut is_released = [false; 12];
        for &r in &released {
            is_released[r] = true;
        }
        let retained: Vec<usize> = (0..12).filter(|&i| !is_released[i]).collect();
        let n_r = released.len();

        let mut k_rr = vec![vec![0.0; n_r]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (rj, &b) in released.iter().enumerate() {
                k_rr[ri][rj] = k[a][b];
            }
        }
        let k_rr_inv = invert_dense(&k_rr).unwrap_or_else(|| {
            // A released-rotation block of a 3-D frame element is positive
            // definite for any physically valid section (EI > 0, GJ > 0), so
            // reaching here means a degenerate section; the caller surfaces
            // the resulting non-finite entries as an input error.
            vec![vec![0.0; n_r]; n_r]
        });

        // correction = K_cr · K_rr⁻¹ · K_rc
        let mut result = [[0.0f64; 12]; 12];
        for &a in &retained {
            for &b in &retained {
                let mut sum = 0.0;
                for r1 in 0..n_r {
                    for r2 in 0..n_r {
                        sum += k[a][released[r1]] * k_rr_inv[r1][r2] * k[released[r2]][b];
                    }
                }
                result[a][b] = k[a][b] - sum;
            }
        }
        result
    }

    /// Static-condense a 12-element local equivalent-load vector.
    ///
    /// Returns `f_c − K_cr·K_rr⁻¹·f_r` in the retained positions and zero in
    /// the released positions.  `k_local` is the **un-condensed** local
    /// stiffness (needed for `K_cr` / `K_rr`); `f` is the consistent load
    /// vector from [`FrameMemberLoad::equivalent_nodal_loads_local`].
    pub fn condense_equivalent_loads(&self, f: [f64; 12], k_local: &[[f64; 12]; 12]) -> [f64; 12] {
        let released = self.releases.released_dofs();
        if released.is_empty() {
            return f;
        }
        let mut is_released = [false; 12];
        for &r in &released {
            is_released[r] = true;
        }
        let retained: Vec<usize> = (0..12).filter(|&i| !is_released[i]).collect();
        let n_r = released.len();

        let mut k_rr = vec![vec![0.0; n_r]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (rj, &b) in released.iter().enumerate() {
                k_rr[ri][rj] = k_local[a][b];
            }
        }
        let k_rr_inv = invert_dense(&k_rr).unwrap_or_else(|| vec![vec![0.0; n_r]; n_r]);

        // x = K_rr⁻¹ · f_r
        let mut x = vec![0.0; n_r];
        for (i, xi) in x.iter_mut().enumerate() {
            let mut sum = 0.0;
            for (r, &rel) in released.iter().enumerate() {
                sum += k_rr_inv[i][r] * f[rel];
            }
            *xi = sum;
        }

        let mut out = [0.0f64; 12];
        for &a in &retained {
            let mut correction = 0.0;
            for (r, &rel) in released.iter().enumerate() {
                correction += k_local[a][rel] * x[r];
            }
            out[a] = f[a] - correction;
        }
        out
    }

    /// Zero the released entries of a local end-force vector.
    ///
    /// A hinge transmits no moment, so the element's end force at a released
    /// rotational DOF is exactly zero; the retained ends carry the hinge's
    /// effect through the condensed response.
    pub fn mask_released_end_forces(&self, mut f: [f64; 12]) -> [f64; 12] {
        for dof in self.releases.released_dofs() {
            f[dof] = 0.0;
        }
        f
    }

    /// Local stiffness **with the element's end releases applied**.
    ///
    /// Identical to [`local_stiffness`](Self::local_stiffness) when nothing
    /// is released.
    pub fn stiffness_with_releases(
        &self,
        pi: (f64, f64, f64),
        pj: (f64, f64, f64),
    ) -> Result<[[f64; 12]; 12], FemError> {
        let k = self.local_stiffness(pi, pj)?;
        Ok(self.condense_matrix(k))
    }

    /// Compute the 12×12 coordinate transformation matrix `T`.
    ///
    /// Maps **global** element DOFs to **local** element DOFs:
    /// `u_local = T · u_global`.
    ///
    /// `T` is block-diagonal with four copies of the 3×3 direction cosine
    /// matrix `R` (rows = local axes in global coordinates). Translations
    /// and rotations transform identically (both are 3D vectors).
    ///
    /// # Errors
    ///
    /// Same as [`local_axes`](Self::local_axes).
    pub fn transformation_matrix(
        &self,
        pi: (f64, f64, f64),
        pj: (f64, f64, f64),
    ) -> Result<[[f64; 12]; 12], FemError> {
        let (x_hat, y_hat, z_hat) = self.local_axes(pi, pj)?;

        // Direction cosine matrix R: rows = local axes in global coordinates
        // R = [ x_hat ]
        //     [ y_hat ]
        //     [ z_hat ]
        let R = [
            [x_hat[0], x_hat[1], x_hat[2]],
            [y_hat[0], y_hat[1], y_hat[2]],
            [z_hat[0], z_hat[1], z_hat[2]],
        ];

        let mut T = [[0.0f64; 12]; 12];

        // Block-diagonal: four copies of R for (trans_i, rot_i, trans_j, rot_j)
        for block in 0..4 {
            let off = block * 3;
            for i in 0..3 {
                for j in 0..3 {
                    T[off + i][off + j] = R[i][j];
                }
            }
        }

        Ok(T)
    }

    /// Compute the 12×12 rigid-end-offset transformation matrix `C` in
    /// **local** coordinates.
    ///
    /// Maps local **node** DOFs to local **flexible-end** DOFs:
    /// `u_flex = C · u_node`.  When the offsets are zero `C` is the identity.
    ///
    /// The matrix is block-diagonal with two 6×6 blocks:
    ///
    /// ```text
    /// C_i = [ I   skew(r_i) ]    (u_flex_i = u_node_i + θ_i × r_i)
    ///       [ 0   I          ]    (θ_flex_i = θ_node_i)
    /// ```
    ///
    /// where `skew(r)·θ = θ × r`.
    pub fn offset_transformation_matrix(&self) -> [[f64; 12]; 12] {
        let mut C = [[0.0f64; 12]; 12];
        // Identity on the diagonal
        for i in 0..12 {
            C[i][i] = 1.0;
        }
        // skew(r) blocks: rows 0..3 (translation) × cols 3..6 (rotation) for each end
        for end in 0..2 {
            let r = if end == 0 { self.offsets.start } else { self.offsets.end };
            let t_off = end * 6; // translation row offset
            let r_off = end * 6 + 3; // rotation col offset
            // skew(r) = [ 0    r_z  -r_y ]
            //           [ -r_z  0    r_x ]
            //           [ r_y  -r_x  0   ]
            C[t_off + 0][r_off + 0] = 0.0;
            C[t_off + 0][r_off + 1] = r[2];
            C[t_off + 0][r_off + 2] = -r[1];
            C[t_off + 1][r_off + 0] = -r[2];
            C[t_off + 1][r_off + 1] = 0.0;
            C[t_off + 1][r_off + 2] = r[0];
            C[t_off + 2][r_off + 0] = r[1];
            C[t_off + 2][r_off + 1] = -r[0];
            C[t_off + 2][r_off + 2] = 0.0;
        }
        C
    }

    /// Compute the 12×12 element stiffness matrix in **global** coordinates,
    /// with the element's end releases and rigid end offsets applied.
    ///
    /// `K_global = (C·T)ᵀ · K_condensed · (C·T)`, where `T` is the
    /// direction-cosine transformation and `C` is the rigid-end-offset
    /// transformation.  Identical to the un-released, un-offset
    /// `Tᵀ·K_local·T` when the element has no releases and zero offsets.
    ///
    /// # Errors
    ///
    /// Same as [`local_stiffness`](Self::local_stiffness).
    pub fn global_stiffness(
        &self,
        pi: (f64, f64, f64),
        pj: (f64, f64, f64),
    ) -> Result<[[f64; 12]; 12], FemError> {
        let T = self.transformation_matrix(pi, pj)?;
        let C = self.offset_transformation_matrix();

        // When offsets are present, compute K_local using the flexible
        // length (node-to-node distance minus the axial offset components).
        // The local axes are still defined by the node positions; only the
        // element length passed to the stiffness routine changes.
        let (x_hat, y_hat, z_hat) = self.local_axes(pi, pj)?;
        let off_i = self.offsets.start;
        let off_j = self.offsets.end;
        let pi_flex = (
            pi.0 + x_hat[0] * off_i[0] + y_hat[0] * off_i[1] + z_hat[0] * off_i[2],
            pi.1 + x_hat[1] * off_i[0] + y_hat[1] * off_i[1] + z_hat[1] * off_i[2],
            pi.2 + x_hat[2] * off_i[0] + y_hat[2] * off_i[1] + z_hat[2] * off_i[2],
        );
        let pj_flex = (
            pj.0 + x_hat[0] * off_j[0] + y_hat[0] * off_j[1] + z_hat[0] * off_j[2],
            pj.1 + x_hat[1] * off_j[0] + y_hat[1] * off_j[1] + z_hat[1] * off_j[2],
            pj.2 + x_hat[2] * off_j[0] + y_hat[2] * off_j[1] + z_hat[2] * off_j[2],
        );
        let k_local = self.stiffness_with_releases(pi_flex, pj_flex)?;

        // Combined transform: TC = C · T  (12×12)
        let mut TC = [[0.0f64; 12]; 12];
        for i in 0..12 {
            for j in 0..12 {
                let mut sum = 0.0;
                for k in 0..12 {
                    sum += C[i][k] * T[k][j];
                }
                TC[i][j] = sum;
            }
        }

        // K_global = TC^T * K_local * TC
        let mut k_global = [[0.0f64; 12]; 12];
        for i in 0..12 {
            for j in 0..12 {
                let mut sum = 0.0;
                for k in 0..12 {
                    for l in 0..12 {
                        sum += TC[k][i] * k_local[k][l] * TC[l][j];
                    }
                }
                k_global[i][j] = sum;
            }
        }

        Ok(k_global)
    }
}

// ---------------------------------------------------------------------------
// DOF enum
// ---------------------------------------------------------------------------

/// A degree of freedom of a 3D frame node.
///
/// 3D frame nodes have 6 DOF: `Ux`, `Uy`, `Uz` (translations) and `Rx`,
/// `Ry`, `Rz` (rotations).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dof3D {
    /// Translation along global X.
    Ux,
    /// Translation along global Y.
    Uy,
    /// Translation along global Z.
    Uz,
    /// Rotation about global X.
    Rx,
    /// Rotation about global Y.
    Ry,
    /// Rotation about global Z.
    Rz,
}

impl Dof3D {
    /// All DOFs in canonical order `[Ux, Uy, Uz, Rx, Ry, Rz]`.
    pub const ALL: [Dof3D; 6] = [
        Dof3D::Ux,
        Dof3D::Uy,
        Dof3D::Uz,
        Dof3D::Rx,
        Dof3D::Ry,
        Dof3D::Rz,
    ];

    /// Raw index: `Ux → 0`, `Uy → 1`, …, `Rz → 5`.
    pub const fn index(self) -> usize {
        match self {
            Dof3D::Ux => 0,
            Dof3D::Uy => 1,
            Dof3D::Uz => 2,
            Dof3D::Rx => 3,
            Dof3D::Ry => 4,
            Dof3D::Rz => 5,
        }
    }

    /// Human-readable name (`"ux"`, …, `"rz"`).
    pub const fn name(self) -> &'static str {
        match self {
            Dof3D::Ux => "ux",
            Dof3D::Uy => "uy",
            Dof3D::Uz => "uz",
            Dof3D::Rx => "rx",
            Dof3D::Ry => "ry",
            Dof3D::Rz => "rz",
        }
    }
}

// ---------------------------------------------------------------------------
// Member loads
// ---------------------------------------------------------------------------

/// A distributed member load for a 3D frame element.
///
/// All intensities are in **local** member coordinates. Positive intensity
/// follows the positive local axis direction.
///
/// # Sign conventions
///
/// - **Axial** (`q_x`): positive in local +x.
/// - **Transverse y** (`q_y`): positive in local +y. Bending about local z
///   with `θ_z = +dv/dx`. Consistent moments: `+qL²/12` at i, `−qL²/12` at j.
/// - **Transverse z** (`q_z`): positive in local +z. Bending about local y
///   with `θ_y = −dw/dx`. Consistent moments: `−qL²/12` at i, `+qL²/12` at j
///   (signs flipped relative to `q_y` due to the right-hand rule).
///
/// For linearly varying loads, `q_i` is the intensity at node i (x=0) and
/// `q_j` at node j (x=L).
#[derive(Debug, Clone, Copy)]
pub enum FrameMemberLoad {
    /// Uniform distributed force along local x (axial). `q_x` in N/m.
    UniformAxial {
        /// Member index.
        member_idx: usize,
        /// Force per unit length (N/m), positive in local +x.
        q_x: f64,
    },
    /// Uniform distributed force along local y. `q_y` in N/m.
    UniformY {
        /// Member index.
        member_idx: usize,
        /// Force per unit length (N/m), positive in local +y.
        q_y: f64,
    },
    /// Uniform distributed force along local z. `q_z` in N/m.
    UniformZ {
        /// Member index.
        member_idx: usize,
        /// Force per unit length (N/m), positive in local +z.
        q_z: f64,
    },
    /// Linearly varying distributed force along local y.
    /// `q_i` at node i (x=0), `q_j` at node j (x=L). N/m.
    LinearY {
        /// Member index.
        member_idx: usize,
        /// Intensity at node i (N/m).
        q_i: f64,
        /// Intensity at node j (N/m).
        q_j: f64,
    },
    /// Linearly varying distributed force along local z.
    /// `q_i` at node i (x=0), `q_j` at node j (x=L). N/m.
    LinearZ {
        /// Member index.
        member_idx: usize,
        /// Intensity at node i (N/m).
        q_i: f64,
        /// Intensity at node j (N/m).
        q_j: f64,
    },
    /// Concentrated force at an arbitrary position along a member.
    ///
    /// `xi` is the nondimensional position ∈ [0, 1]: `xi = 0` at node i,
    /// `xi = 1` at node j.  `f_x`, `f_y`, `f_z` are force components in
    /// **local** coordinates (N).  Positive values act in the positive
    /// local axis direction.
    PointLoad {
        /// Member index.
        member_idx: usize,
        /// Nondimensional position along the member (0 = node i, 1 = node j).
        xi: f64,
        /// Local axial force component (N), positive in local +x.
        f_x: f64,
        /// Local transverse force component (N), positive in local +y.
        f_y: f64,
        /// Local transverse force component (N), positive in local +z.
        f_z: f64,
    },
    /// Uniform temperature change plus through-depth gradients on a member.
    ///
    /// Uses the section's [`FrameSection3D::alpha`]. `delta_t` produces an
    /// axial thermal strain `ε₀ = α·ΔT`; the gradients produce free thermal
    /// curvatures. Because the section carries no depth, the gradients are
    /// supplied directly as temperature gradients (K/m) rather than edge
    /// temperatures: `grad_y = dT/dy` (through the local-y dimension, bending
    /// about local z) and `grad_z = dT/dz` (through the local-z dimension,
    /// bending about local y).
    Temperature {
        /// Member index.
        member_idx: usize,
        /// Uniform temperature change ΔT (K), positive = heating.
        delta_t: f64,
        /// Temperature gradient `dT/dy` (K/m), causing bending about local z.
        grad_y: f64,
        /// Temperature gradient `dT/dz` (K/m), causing bending about local y.
        grad_z: f64,
    },
    /// Member prestress: an initial axial force with **tension positive**.
    ///
    /// `force` (N) is the axial force in the member at zero displacement.
    /// Positive values tension the member (equivalent to cooling for an
    /// otherwise unrestrained member). Self-equilibrated within the member.
    Prestress {
        /// Member index.
        member_idx: usize,
        /// Initial axial force (N), tension positive.
        force: f64,
    },
}

impl FrameMemberLoad {
    /// Return the member index referenced by this load.
    pub fn member_idx(&self) -> usize {
        match *self {
            FrameMemberLoad::UniformAxial { member_idx, .. }
            | FrameMemberLoad::UniformY { member_idx, .. }
            | FrameMemberLoad::UniformZ { member_idx, .. }
            | FrameMemberLoad::LinearY { member_idx, .. }
            | FrameMemberLoad::LinearZ { member_idx, .. }
            | FrameMemberLoad::PointLoad { member_idx, .. }
            | FrameMemberLoad::Temperature { member_idx, .. }
            | FrameMemberLoad::Prestress { member_idx, .. } => member_idx,
        }
    }

    /// Check that every numeric parameter of this load is finite.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] naming the offending parameter.
    pub fn validate_finite(&self) -> Result<(), FemError> {
        let check = |label: &str, value: f64| -> Result<(), FemError> {
            if value.is_finite() {
                Ok(())
            } else {
                Err(FemError::InvalidInput(format!(
                    "member load {label} must be finite, got {value}"
                )))
            }
        };
        match *self {
            FrameMemberLoad::UniformAxial { q_x, .. } => check("q_x", q_x),
            FrameMemberLoad::UniformY { q_y, .. } => check("q_y", q_y),
            FrameMemberLoad::UniformZ { q_z, .. } => check("q_z", q_z),
            FrameMemberLoad::LinearY { q_i, q_j, .. } => {
                check("q_i", q_i)?;
                check("q_j", q_j)
            }
            FrameMemberLoad::LinearZ { q_i, q_j, .. } => {
                check("q_i", q_i)?;
                check("q_j", q_j)
            }
            FrameMemberLoad::PointLoad {
                xi, f_x, f_y, f_z, ..
            } => {
                check("xi", xi)?;
                check("f_x", f_x)?;
                check("f_y", f_y)?;
                check("f_z", f_z)
            }
            FrameMemberLoad::Temperature {
                delta_t,
                grad_y,
                grad_z,
                ..
            } => {
                check("delta_t", delta_t)?;
                check("grad_y", grad_y)?;
                check("grad_z", grad_z)
            }
            FrameMemberLoad::Prestress { force, .. } => check("force", force),
        }
    }

    /// Return the same load scaled by `factor`.
    ///
    /// Linear in every intensity, so `scaled(a) + scaled(b)` produces the same
    /// equivalent nodal loads as a single load of intensity `a + b`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `factor` is not finite.
    pub fn scaled(&self, factor: f64) -> Result<FrameMemberLoad, FemError> {
        if !factor.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "member load scale factor must be finite, got {factor}"
            )));
        }
        Ok(match *self {
            FrameMemberLoad::UniformAxial { member_idx, q_x } => FrameMemberLoad::UniformAxial {
                member_idx,
                q_x: factor * q_x,
            },
            FrameMemberLoad::UniformY { member_idx, q_y } => FrameMemberLoad::UniformY {
                member_idx,
                q_y: factor * q_y,
            },
            FrameMemberLoad::UniformZ { member_idx, q_z } => FrameMemberLoad::UniformZ {
                member_idx,
                q_z: factor * q_z,
            },
            FrameMemberLoad::LinearY {
                member_idx,
                q_i,
                q_j,
            } => FrameMemberLoad::LinearY {
                member_idx,
                q_i: factor * q_i,
                q_j: factor * q_j,
            },
            FrameMemberLoad::LinearZ {
                member_idx,
                q_i,
                q_j,
            } => FrameMemberLoad::LinearZ {
                member_idx,
                q_i: factor * q_i,
                q_j: factor * q_j,
            },
            FrameMemberLoad::PointLoad {
                member_idx,
                xi,
                f_x,
                f_y,
                f_z,
            } => FrameMemberLoad::PointLoad {
                member_idx,
                xi,
                f_x: factor * f_x,
                f_y: factor * f_y,
                f_z: factor * f_z,
            },
            FrameMemberLoad::Temperature {
                member_idx,
                delta_t,
                grad_y,
                grad_z,
            } => FrameMemberLoad::Temperature {
                member_idx,
                delta_t: factor * delta_t,
                grad_y: factor * grad_y,
                grad_z: factor * grad_z,
            },
            FrameMemberLoad::Prestress { member_idx, force } => FrameMemberLoad::Prestress {
                member_idx,
                force: factor * force,
            },
        })
    }

    /// Compute the 12-component equivalent nodal load vector in **local**
    /// coordinates.
    ///
    /// Derived from the Euler–Bernoulli consistent load formulation
    /// (shape-function integration). For uniform loads the familiar
    /// `qL/2` force and `qL²/12` moment coefficients appear. For linearly
    /// varying loads the exact consistent vector is used (no averaging).
    ///
    /// # Bending sign conventions
    ///
    /// - **Bending about z** (local y load): `θ_z = +dv/dx`, moments
    ///   `+qL²/12` at i, `−qL²/12` at j.
    /// - **Bending about y** (local z load): `θ_y = −dw/dx`, moments
    ///   `−qL²/12` at i, `+qL²/12` at j.
    /// Loads that depend on section/material data ([`FrameMemberLoad::Temperature`]
    /// and [`FrameMemberLoad::Prestress`]) contribute nothing here; use
    /// [`FrameMemberLoad::equivalent_nodal_loads_with_section`].
    pub fn equivalent_nodal_loads_local(&self, L: f64) -> [f64; 12] {
        let mut f = [0.0f64; 12];
        match *self {
            FrameMemberLoad::UniformAxial { q_x, .. } => {
                f[0] = q_x * L / 2.0;
                f[6] = q_x * L / 2.0;
            }
            FrameMemberLoad::UniformY { q_y, .. } => {
                f[1] = q_y * L / 2.0;
                f[5] = q_y * L * L / 12.0;
                f[7] = q_y * L / 2.0;
                f[11] = -q_y * L * L / 12.0;
            }
            FrameMemberLoad::UniformZ { q_z, .. } => {
                f[2] = q_z * L / 2.0;
                f[4] = -q_z * L * L / 12.0;
                f[8] = q_z * L / 2.0;
                f[10] = q_z * L * L / 12.0;
            }
            FrameMemberLoad::LinearY { q_i, q_j, .. } => {
                f[1] = L * (7.0 * q_i + 3.0 * q_j) / 20.0;
                f[5] = L * L * (3.0 * q_i + 2.0 * q_j) / 60.0;
                f[7] = L * (3.0 * q_i + 7.0 * q_j) / 20.0;
                f[11] = -L * L * (2.0 * q_i + 3.0 * q_j) / 60.0;
            }
            FrameMemberLoad::LinearZ { q_i, q_j, .. } => {
                f[2] = L * (7.0 * q_i + 3.0 * q_j) / 20.0;
                f[4] = -L * L * (3.0 * q_i + 2.0 * q_j) / 60.0;
                f[8] = L * (3.0 * q_i + 7.0 * q_j) / 20.0;
                f[10] = L * L * (2.0 * q_i + 3.0 * q_j) / 60.0;
            }
            FrameMemberLoad::PointLoad {
                xi, f_x, f_y, f_z, ..
            } => {
                let xi2 = xi * xi;
                let xi3 = xi2 * xi;
                let one_minus_xi = 1.0 - xi;

                let n1 = 1.0 - 3.0 * xi2 + 2.0 * xi3;
                let n2 = L * xi * one_minus_xi * one_minus_xi;
                let n3 = xi2 * (3.0 - 2.0 * xi);
                let n4 = -L * xi2 * one_minus_xi;

                if f_x != 0.0 {
                    f[0] = f_x * one_minus_xi;
                    f[6] = f_x * xi;
                }
                if f_y != 0.0 {
                    f[1] = f_y * n1;
                    f[5] = f_y * n2;
                    f[7] = f_y * n3;
                    f[11] = f_y * n4;
                }
                if f_z != 0.0 {
                    f[2] = f_z * n1;
                    f[4] = -f_z * n2;
                    f[8] = f_z * n3;
                    f[10] = -f_z * n4;
                }
            }
            // These variants need section/material data and contribute
            // nothing here; use `equivalent_nodal_loads_with_section`.
            FrameMemberLoad::Temperature { .. } | FrameMemberLoad::Prestress { .. } => {}
        }
        f
    }

    /// Like [`FrameMemberLoad::equivalent_nodal_loads_local`] but resolves
    /// member loads that require section/material data.
    ///
    /// Geometry-only loads are delegated unchanged. Temperature and prestress
    /// loads contribute as follows (all in local coordinates):
    ///
    /// - **Temperature** uses the section's thermal expansion coefficient
    ///   `α`: the uniform part gives an axial thermal load
    ///   `f[0] = -E·A·α·ΔT`, `f[6] = +E·A·α·ΔT` (a restrained member heats into
    ///   compression); the gradient `grad_y = dT/dy` produces a free curvature
    ///   about local z with end moments of magnitude `M_z = E·Iz·α·grad_y`,
    ///   and `grad_z = dT/dz` a curvature about local y with
    ///   `M_y = E·Iy·α·grad_z`.
    /// - **Prestress** with tension-positive `N0` gives `f[0] = +N0`,
    ///   `f[6] = -N0`.
    ///
    /// A section with `alpha == 0` makes temperature loads contribute nothing.
    pub fn equivalent_nodal_loads_with_section(
        &self,
        L: f64,
        section: &FrameSection3D,
    ) -> [f64; 12] {
        let mut f = self.equivalent_nodal_loads_local(L);
        match *self {
            FrameMemberLoad::Temperature {
                delta_t,
                grad_y,
                grad_z,
                ..
            } => {
                let alpha = section.alpha();
                let n_th = section.E() * section.area() * alpha * delta_t;
                f[0] -= n_th;
                f[6] += n_th;

                let m_z = section.E() * section.iz() * alpha * grad_y;
                f[5] -= m_z;
                f[11] += m_z;

                let m_y = section.E() * section.iy() * alpha * grad_z;
                f[4] += m_y;
                f[10] -= m_y;
            }
            FrameMemberLoad::Prestress { force, .. } => {
                f[0] += force;
                f[6] -= force;
            }
            _ => {}
        }
        f
    }
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------

/// 3D frame node with 6 DOF: `[ux, uy, uz, rx, ry, rz]`.
///
/// Fields are private; use getter methods (`id()`, `x()`, `y()`, `z()`)
/// to read.
#[derive(Debug, Clone, Copy)]
pub struct FrameNode3D {
    id: usize,
    x: f64,
    y: f64,
    z: f64,
}

impl FrameNode3D {
    /// Create a node at `(x, y, z)` with the given `id`.
    pub fn new(id: usize, x: f64, y: f64, z: f64) -> Self {
        Self { id, x, y, z }
    }

    /// Node index.
    pub fn id(&self) -> usize {
        self.id
    }
    /// X coordinate.
    pub fn x(&self) -> f64 {
        self.x
    }
    /// Y coordinate.
    pub fn y(&self) -> f64 {
        self.y
    }
    /// Z coordinate.
    pub fn z(&self) -> f64 {
        self.z
    }
    /// Return coordinates as `(x, y, z)`.
    pub fn coords(&self) -> (f64, f64, f64) {
        (self.x, self.y, self.z)
    }
}

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

/// A two-node **elastic link** (spring) added to a [`FrameModel3D`].
///
/// The link carries a diagonal stiffness in its own local axes (axial,
/// transverse, torsional, bending — see [`SpringStiffness`]) and is assembled
/// into the global system alongside the frame members.
#[derive(Debug, Clone, Copy)]
pub struct FrameSpring {
    node_i: usize,
    node_j: usize,
    stiffness: SpringStiffness,
    ref_vec: [f64; 3],
}

impl FrameSpring {
    /// Start node index.
    pub fn node_i(&self) -> usize {
        self.node_i
    }
    /// End node index.
    pub fn node_j(&self) -> usize {
        self.node_j
    }
    /// Local-axis diagonal stiffness.
    pub fn stiffness(&self) -> SpringStiffness {
        self.stiffness
    }
    /// Orientation reference vector for the local axes.
    pub fn ref_vec(&self) -> [f64; 3] {
        self.ref_vec
    }
}

/// A uniform pressure load on a flat shell element of a
/// [`FrameModel3D`] / [`FrameLoadCase3D`](crate::loadcase3d::FrameLoadCase3D).
///
/// # Direction
///
/// `pressure` acts along the element's **positive local normal** — the
/// right-hand-rule normal of the counter-clockwise node order (see
/// [`FrameModel3D::add_shell_quad4`]).  Reversing the node order flips the
/// load direction rather than requiring a negative pressure.
///
/// # Units and surface
///
/// N/m² on the element's **flat reference surface** (the undeformed quad).
/// The load is **not** a follower pressure: linear static analysis does not
/// update the geometry, so the direction stays fixed at the undeformed
/// configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameShellLoad {
    /// Index into [`FrameModel3D::shells`].
    pub shell: usize,
    /// Pressure in N/m², positive along the element's positive local normal.
    pub pressure: f64,
}

/// A uniform **body load** on a flat shell element of a
/// [`FrameModel3D`] / [`FrameLoadCase3D`](crate::loadcase3d::FrameLoadCase3D).
///
/// # Direction and magnitude
///
/// Unlike [`FrameShellLoad`] (a pressure along the element's **normal**), this
/// load has its own global `direction`, so it can represent gravity on a wall
/// whose normal is horizontal.  [`FrameShellBodyLoad::new`] unit-normalises the
/// direction, so a stored load always carries a unit vector.
///
/// `magnitude` is the force per unit **area** (N/m²) of the element's flat
/// reference surface.  A self weight is `magnitude = ρ · g · t` with
/// `direction` along gravity and `t` the shell thickness.  The consistent
/// nodal loads are formed by [`shell::element_body_load`]:
///
/// ```text
/// f_e[6·i + k] = magnitude · direction[k] · ∫ N_i dA
/// ```
///
/// (2×2 Gauss, translational DOFs only).  The resultant is
/// `magnitude · A · direction` acting at the element centroid.
///
/// # Units
///
/// N/m² on the undeformed element area.  Not a follower load: linear static
/// analysis keeps the direction fixed at the undeformed configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameShellBodyLoad {
    /// Index into [`FrameModel3D::shells`].
    pub shell: usize,
    /// Unit vector giving the load axis (unit-normalised by [`Self::new`]).
    pub direction: [f64; 3],
    /// Force per unit area (N/m²), positive along `direction`.
    pub magnitude: f64,
}

impl FrameShellBodyLoad {
    /// Create a validated body load, unit-normalising `direction`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `magnitude` or a direction component is
    /// not finite, or if `direction` is the zero vector.
    pub fn new(shell: usize, direction: [f64; 3], magnitude: f64) -> Result<Self, FemError> {
        if !magnitude.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell body load magnitude must be finite, got {magnitude}"
            )));
        }
        for (k, &c) in direction.iter().enumerate() {
            if !c.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "shell body load direction component {k} must be finite, got {c}"
                )));
            }
        }
        let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
        if norm == 0.0 {
            return Err(FemError::InvalidInput(
                "shell body load direction must be a non-zero vector".to_string(),
            ));
        }
        Ok(Self {
            shell,
            direction: [
                direction[0] / norm,
                direction[1] / norm,
                direction[2] / norm,
            ],
            magnitude,
        })
    }
}

/// Outcome of one element's self-weight contribution.
///
/// A material with no usable density is **excluded** from self weight rather
/// than treated as massless-by-assumption: no load is added, and the caller is
/// told so it can report the element instead of silently dropping its weight.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelfWeightStatus {
    /// A body load with `ρ · g` (or `ρ · g · t` for a shell) was added.
    Applied,
    /// The density was missing or zero, so nothing was added.
    NoDensity,
}

/// A uniform **body load** on a solid element of a
/// [`FrameModel3D`] / [`FrameLoadCase3D`](crate::loadcase3d::FrameLoadCase3D).
///
/// # Direction and magnitude
///
/// `direction` is the load axis; [`FrameModel3D::add_solid_load`] unit-normalises
/// it, so a stored `FrameSolidLoad` always carries a unit vector.
/// `magnitude` is the force per unit **volume** (N/m³) — a self-weight is
/// `magnitude = ρ·g` with `direction` pointing along gravity.  The total force
/// applied to the element is `magnitude · V · direction` and it acts at the
/// element's centroid (the consistent nodal loads are statically equivalent to
/// that resultant, see [`solid::element_body_load`]).
///
/// # Units
///
/// N/m³ on the undeformed element volume.  The load is not a follower load:
/// linear static analysis does not update the geometry, so the direction stays
/// fixed at the undeformed configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FrameSolidLoad {
    /// Index into [`FrameModel3D::solids`].
    pub element: usize,
    /// Unit vector giving the load axis (unit-normalised on add).
    pub direction: [f64; 3],
    /// Force per unit volume (N/m³), positive along `direction`.
    pub magnitude: f64,
}

/// 3D frame model: nodes, members, nodal loads, and support conditions.
///
/// # Global DOF mapping
///
/// Each node has 6 **global** DOFs `[ux, uy, uz, rx, ry, rz]`.
/// DOF index: `dof(node, d) = 6·node + d`.
///
/// Flat shell elements ([`add_shell_quad4`](Self::add_shell_quad4)) use the
/// same six DOF per node, so a shell and a member meeting at a node share it.
///
/// Solid continuum elements ([`add_solid_tet4`](Self::add_solid_tet4),
/// [`add_solid_hex8`](Self::add_solid_hex8)) need only the three translations
/// of a node, so they introduce a per-node **DOF set**
/// ([`NodeDofSet`](crate::NodeDofSet)): a node claimed by a solid and by
/// nothing else carries `[ux, uy, uz]`, every other node keeps all six.  The
/// resulting global numbering is produced by a [`DofMap`](crate::DofMap): it is
/// exactly `6·node + dof` for every model without 3-DOF nodes (so all
/// pre-solid results stay bit-identical), and a deterministic compaction
/// otherwise.  See [`dof_map`](Self::dof_map) and the
/// [`dofmap`](crate::dofmap) module for the numbering rule.
///
/// # Conventions
///
/// - Nodal loads are in **global** coordinates.
/// - Prescribed DOFs are enforced by static condensation (no penalty).
/// - Multiple loads at the same node/DOF **accumulate**.
/// - `fix_dof` is **idempotent** for the same value; re-fixing the same DOF
///   to a different value returns [`FemError::InvalidInput`].
///
/// Fields are private; use accessor methods (`n_nodes()`, `n_members()`,
/// `node()`, `member()`, …) to read.
/// A rigid link tying a slave node's 6 DOFs to a master node's 6 DOFs.
///
/// The slave displacements are fully determined by the master's through the
/// rigid-body constraint:
///
/// - `t_s = t_m + θ_m × r`  (translations)
/// - `θ_s = θ_m`            (rotations)
///
/// where `r = offset = slave_position − master_position`.
///
/// Topological restrictions (enforced by [`FrameModel3D::add_rigid_link`]):
/// - `master ≠ slave`
/// - A node may be slave of at most one rigid link.
/// - A master cannot itself be a slave (no chained links).
/// - A slave node must not be independently restrained.
#[derive(Debug, Clone)]
pub struct FrameRigidLink {
    /// Master node index.
    pub master: usize,
    /// Slave node index.
    pub slave: usize,
    /// Lever arm `slave_position − master_position` (global).
    pub offset: [f64; 3],
}

/// An inclined (skew) support that constrains DOFs in a local coordinate
/// system rotated about the global Z axis by `angle_deg`.
///
/// The local axes are `(x', y', z')` where `z' = z` and `(x', y')` is
/// `(x, y)` rotated by `angle_deg`.  Each of the 6 local DOFs may be
/// constrained to a prescribed value or left free.
///
/// Implemented by rotating the node's 6 DOFs in the global system before
/// constraint elimination, then rotating the solution back — the same
/// direct-transformation approach used by the 2-D `inclined_roller`.
#[derive(Debug, Clone, PartialEq)]
pub struct InclinedSupport3D {
    /// Node index.
    pub node_idx: usize,
    /// Rotation angle about the global Z axis [degrees].
    pub angle_deg: f64,
    /// Which local DOFs are constrained: `[Ux', Uy', Uz', Rx', Ry', Rz']`.
    pub constrained: [bool; 6],
    /// Prescribed values for constrained DOFs (None → 0.0).
    pub prescribed: [Option<f64>; 6],
}

///
/// # Snapshot semantics
///
/// [`FrameSolver3D::from_model`] clones the model. Mutating a `FrameModel3D`
/// after building a solver does not affect that solver.
#[derive(Debug, Clone)]
pub struct FrameModel3D {
    nodes: Vec<FrameNode3D>,
    members: Vec<FrameElement3D>,
    /// Two-node elastic links between members.
    springs: Vec<FrameSpring>,
    /// Flat 4-node shell elements sharing the frame's global DOF.
    shells: Vec<ShellElement>,
    /// Uniform pressure loads on the shells (model-level, see
    /// [`FrameModel3D::add_shell_pressure`]).
    shell_loads: Vec<FrameShellLoad>,
    /// Uniform body loads on the shells along an explicit global direction
    /// (model-level, see [`FrameModel3D::add_shell_body_load`]).  Kept apart
    /// from `shell_loads` because a body load is **not** a pressure.
    shell_body_loads: Vec<FrameShellBodyLoad>,
    /// Solid continuum elements (`Tet4` / `Hex8`) sharing the global system.
    solids: Vec<SolidElement>,
    /// Uniform body loads on the solid elements (model-level, see
    /// [`FrameModel3D::add_solid_load`]).
    solid_loads: Vec<FrameSolidLoad>,
    /// Grounded springs as `(node, dof, stiffness)`.
    ground_springs: Vec<(usize, usize, f64)>,
    nodal_forces: Vec<(usize, usize, f64)>,
    fixed_dofs: Vec<(usize, usize, f64)>,
    member_loads: Vec<FrameMemberLoad>,
    /// Distributed mass per unit length (ρ·A) of each member (parallel to
    /// `members`); used by [`modal`](FrameModel3D::modal).
    member_mass_per_length: Vec<f64>,
    /// Extra point mass `[mx, my, mz]` at each node (parallel to `nodes`).
    nodal_masses: Vec<[f64; 3]>,
    /// Per-node DOF-set claim state, parallel to `nodes`.  A node starts
    /// [`NodeDofClaim::Unset`] (implicitly 6 DOFs); a solid claims it
    /// [`NodeDofClaim::Solid`] (3 DOFs) unless a 6-DOF element already claimed
    /// it [`NodeDofClaim::Full`].
    node_dof_claims: Vec<NodeDofClaim>,
    /// Rigid master–slave links.  Slave DOFs are condensed out of the global
    /// system via the affine transformation `u = T·u_i + c` (see
    /// [`MasterSlaveTransform`]).
    rigid_links: Vec<FrameRigidLink>,
    /// Inclined (skew) supports — DOFs constrained in a rotated local frame.
    inclined_supports: Vec<InclinedSupport3D>,
}

/// How a node's DOF set was established while elements were added.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum NodeDofClaim {
    /// No element has claimed the node yet — it carries the default 6 DOFs.
    Unset,
    /// A 6-DOF element (member / shell / spring) claimed the node: 6 DOFs.
    Full,
    /// A solid element claimed the node: translations only (3 DOFs).
    Solid,
}

impl Default for FrameModel3D {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameModel3D {
    /// Create an empty 3D frame model.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            members: Vec::new(),
            springs: Vec::new(),
            shells: Vec::new(),
            shell_loads: Vec::new(),
            shell_body_loads: Vec::new(),
            solids: Vec::new(),
            solid_loads: Vec::new(),
            ground_springs: Vec::new(),
            nodal_forces: Vec::new(),
            fixed_dofs: Vec::new(),
            member_loads: Vec::new(),
            member_mass_per_length: Vec::new(),
            nodal_masses: Vec::new(),
            node_dof_claims: Vec::new(),
            rigid_links: Vec::new(),
            inclined_supports: Vec::new(),
        }
    }

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }
    /// Number of members.
    pub fn n_members(&self) -> usize {
        self.members.len()
    }
    /// Borrow node at `idx`, or `None` if out of bounds.
    pub fn node(&self, idx: usize) -> Option<&FrameNode3D> {
        self.nodes.get(idx)
    }
    /// Borrow member at `idx`, or `None` if out of bounds.
    pub fn member(&self, idx: usize) -> Option<&FrameElement3D> {
        self.members.get(idx)
    }

    /// Number of two-node elastic links.
    pub fn n_springs(&self) -> usize {
        self.springs.len()
    }
    /// Number of grounded springs.
    pub fn n_ground_springs(&self) -> usize {
        self.ground_springs.len()
    }
    /// The elastic links.
    pub fn springs(&self) -> &[FrameSpring] {
        &self.springs
    }
    /// The grounded springs as `(node, dof, stiffness)`.
    pub fn ground_springs(&self) -> &[(usize, usize, f64)] {
        &self.ground_springs
    }

    /// The rigid master–slave links, in insertion order.
    pub fn rigid_links(&self) -> &[FrameRigidLink] {
        &self.rigid_links
    }

    /// Number of rigid links.
    pub fn n_rigid_links(&self) -> usize {
        self.rigid_links.len()
    }

    /// Add a rigid link tying `slave` rigidly to `master`.
    ///
    /// The slave node's 6 DOFs become fully determined by the master's
    /// through `t_s = t_m + θ_m × r`, `θ_s = θ_m`, where `r` is the lever arm
    /// computed from the node coordinates.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if a node is out of range;
    /// [`FemError::InvalidModel`] if `master == slave`, if `slave` is already
    /// a slave of another link, or if `master` is itself a slave (chained
    /// links are not supported).
    pub fn add_rigid_link(&mut self, master: usize, slave: usize) -> Result<usize, FemError> {
        if master >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "rigid link master {master} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if slave >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "rigid link slave {slave} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if master == slave {
            return Err(FemError::InvalidModel(
                "rigid link needs two distinct nodes".to_string(),
            ));
        }
        if self.rigid_links.iter().any(|l| l.slave == slave) {
            return Err(FemError::InvalidModel(format!(
                "node {slave} is already a slave of a rigid link"
            )));
        }
        if self.rigid_links.iter().any(|l| l.slave == master) {
            return Err(FemError::InvalidModel(format!(
                "node {master} is a slave of another rigid link (chained links are not supported)"
            )));
        }
        let (mx, my, mz) = self.nodes[master].coords();
        let (sx, sy, sz) = self.nodes[slave].coords();
        self.rigid_links.push(FrameRigidLink {
            master,
            slave,
            offset: [sx - mx, sy - my, sz - mz],
        });
        Ok(self.rigid_links.len() - 1)
    }

    /// Add an inclined (skew) support at a node.
    ///
    /// The support constrains DOFs in a local frame rotated about the global Z
    /// axis by `angle_deg`.  `constrained[d]` selects which of the 6 local
    /// DOFs `[Ux', Uy', Uz', Rx', Ry', Rz']` are restrained; `prescribed[d]`
    /// gives the prescribed value (`None` → 0.0).
    ///
    /// Returns the index of the support in `self.inclined_supports`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    /// [`FemError::InvalidModel`] if the node already has an inclined support or
    /// is a rigid-link slave.
    pub fn add_inclined_support(
        &mut self,
        node_idx: usize,
        angle_deg: f64,
        constrained: [bool; 6],
        prescribed: [Option<f64>; 6],
    ) -> Result<usize, FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "inclined support node {node_idx} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if self.inclined_supports.iter().any(|s| s.node_idx == node_idx) {
            return Err(FemError::InvalidModel(format!(
                "node {node_idx} already has an inclined support"
            )));
        }
        if self.rigid_links.iter().any(|l| l.slave == node_idx) {
            return Err(FemError::InvalidModel(format!(
                "node {node_idx} is a rigid-link slave; cannot add inclined support"
            )));
        }
        if !constrained.iter().any(|&c| c) {
            return Err(FemError::InvalidModel(format!(
                "inclined support at node {node_idx} constrains no DOFs"
            )));
        }
        self.inclined_supports.push(InclinedSupport3D {
            node_idx,
            angle_deg,
            constrained,
            prescribed,
        });
        Ok(self.inclined_supports.len() - 1)
    }

    /// Number of flat shell elements.
    pub fn n_shells(&self) -> usize {
        self.shells.len()
    }
    /// Borrow the shell element at `idx`, or `None` if out of bounds.
    pub fn shell(&self, idx: usize) -> Option<&ShellElement> {
        self.shells.get(idx)
    }
    /// The flat shell elements, in insertion order.
    pub fn shells(&self) -> &[ShellElement] {
        &self.shells
    }

    /// Add a flat 4-node shell element with the default shear correction
    /// factor (`5/6`).
    ///
    /// The element shares the frame's **global** DOF — `6·node + d` with
    /// `[ux, uy, uz, rx, ry, rz]` — so a node used by a shell and by a member
    /// is one and the same node, and a frame member framing into a plate
    /// transfers force and moment through it.
    ///
    /// # Winding
    ///
    /// `nodes` must be ordered counter-clockwise **seen from the element's
    /// positive local normal** (the normal follows from the node order; see
    /// [`shell::element_global_stiffness`]).
    ///
    /// # Modelling limitation — drilling stiffness
    ///
    /// The flat shell's drilling rotation (rotation about the element normal)
    /// is not coupled to either the membrane or the bending field; it is only
    /// stabilised by an artificial stiffness of `1e-3 · G · t · A` on the
    /// local-normal rotation.  A frame member framing **into** a plate
    /// therefore appears torsionally weak about that normal: the plate offers
    /// almost no rotational restraint there.  That is a limitation of the
    /// flat-shell formulation, not an assembly error, and it is why shells
    /// cannot be used for buckling or modal analysis (see [`Self::modal`] and
    /// [`Self::buckling`]).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `thickness` is not finite and positive;
    /// [`FemError::InvalidModel`] if a node index is out of range, the four
    /// indices are not distinct, or the geometry is degenerate (coincident
    /// nodes, zero area, colinear nodes).
    pub fn add_shell_quad4(
        &mut self,
        nodes: [usize; 4],
        material: ShellMaterial,
        thickness: f64,
    ) -> Result<usize, FemError> {
        self.add_shell_quad4_with_shear(
            nodes,
            material,
            thickness,
            crate::plate::DEFAULT_SHEAR_CORRECTION,
        )
    }

    /// Add a flat 4-node shell element with an explicit shear correction
    /// factor.
    ///
    /// See [`Self::add_shell_quad4`] for the DOF convention, the winding
    /// requirement and the drilling-stiffness limitation.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `thickness` or `shear_correction` is not
    /// finite and positive; [`FemError::InvalidModel`] if a node index is out
    /// of range, the four indices are not distinct, or the geometry is
    /// degenerate.
    pub fn add_shell_quad4_with_shear(
        &mut self,
        nodes: [usize; 4],
        material: ShellMaterial,
        thickness: f64,
        shear_correction: f64,
    ) -> Result<usize, FemError> {
        if !thickness.is_finite() || thickness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "shell thickness must be finite and positive, got {thickness}"
            )));
        }
        if !shear_correction.is_finite() || shear_correction <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "shear correction factor must be finite and positive, got {shear_correction}"
            )));
        }
        for (i, a) in nodes.iter().enumerate() {
            if *a >= self.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "shell references node {a}, but only {} nodes exist",
                    self.nodes.len()
                )));
            }
            if nodes[i + 1..].contains(a) {
                return Err(FemError::InvalidModel(format!(
                    "shell has a repeated node index {a}"
                )));
            }
        }
        let coords = self.shell_coords(&nodes);
        shell::validate_geometry(&coords)?;
        let shell_idx = self.shells.len();
        for &n in &nodes {
            self.claim_node_full(n, &format!("shell {shell_idx}"))?;
        }
        self.shells.push(ShellElement {
            nodes,
            material,
            thickness,
            shear_correction,
        });
        Ok(self.shells.len() - 1)
    }

    /// Global coordinates of a shell's four nodes, in element order.
    fn shell_coords(&self, nodes: &[usize; 4]) -> [[f64; 3]; 4] {
        let mut coords = [[0.0_f64; 3]; 4];
        for (i, &n) in nodes.iter().enumerate() {
            coords[i] = [self.nodes[n].x, self.nodes[n].y, self.nodes[n].z];
        }
        coords
    }

    /// The model's shell pressure loads, in insertion order.
    pub fn shell_loads(&self) -> &[FrameShellLoad] {
        &self.shell_loads
    }

    /// Add a uniform pressure (N/m²) on shell `shell`.
    ///
    /// The pressure acts along the element's **positive local normal** (the
    /// right-hand-rule normal of its counter-clockwise node order) on the flat
    /// reference surface.  Multiple calls accumulate; the consistent nodal
    /// loads are formed at assembly time by
    /// [`shell::element_pressure_load`] (2×2 Gauss, translational DOFs only).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `pressure` is not finite or `shell` is
    /// out of bounds.
    pub fn add_shell_pressure(&mut self, shell: usize, pressure: f64) -> Result<(), FemError> {
        if !pressure.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell pressure must be finite, got {pressure}"
            )));
        }
        if shell >= self.shells.len() {
            return Err(FemError::InvalidInput(format!(
                "shell pressure references shell {shell} out of bounds (max {})",
                self.shells.len().saturating_sub(1)
            )));
        }
        self.shell_loads.push(FrameShellLoad { shell, pressure });
        Ok(())
    }

    /// The model's shell **body** loads, in insertion order.
    ///
    /// These are separate from [`shell_loads`](Self::shell_loads): each one
    /// acts along its own global `direction`, not along the element normal.
    pub fn shell_body_loads(&self) -> &[FrameShellBodyLoad] {
        &self.shell_body_loads
    }

    /// Add a uniform body load (N/m²) along `direction` on shell `shell`.
    ///
    /// `direction` is unit-normalised here, so a stored
    /// [`FrameShellBodyLoad`] always carries a unit vector; `magnitude` is the
    /// force per unit area of the flat reference surface.  The consistent
    /// nodal loads (`f_e[6·i + k] = magnitude · direction[k] · ∫ N_i dA`,
    /// 2×2 Gauss, translations only) are formed at assembly time by
    /// [`shell::element_body_load`], so a prepared case and a direct solve
    /// agree.  Multiple calls accumulate.
    ///
    /// This is **not** a pressure: a pressure follows the element normal,
    /// while a body load keeps the global direction you pass — use this one
    /// for self weight on a wall whose normal is horizontal.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `shell` is out of bounds, `magnitude` or
    /// a direction component is non-finite, or `direction` is a zero vector.
    pub fn add_shell_body_load(
        &mut self,
        shell: usize,
        direction: [f64; 3],
        magnitude: f64,
    ) -> Result<(), FemError> {
        if shell >= self.shells.len() {
            return Err(FemError::InvalidInput(format!(
                "shell body load references shell {shell} out of bounds (max {})",
                self.shells.len().saturating_sub(1)
            )));
        }
        self.shell_body_loads
            .push(FrameShellBodyLoad::new(shell, direction, magnitude)?);
        Ok(())
    }

    /// Add one shell's self weight as a body load along `gravity`.
    ///
    /// The load is `magnitude = density · g · thickness` (N/m² on the shell's
    /// flat reference area), applied along `gravity`, which is unit-normalised
    /// into the load direction; `g` is the gravitational acceleration (m/s²)
    /// and `factor` the load-case self-weight multiplier.  The shell thickness
    /// comes from the element, so a 200 mm slab is heavier than a 100 mm one.
    ///
    /// `density` is the material's mass density in kg/m³.  A `None` or zero
    /// density means the material declares no mass: **nothing is added** and
    /// [`SelfWeightStatus::NoDensity`] is returned so the caller can report the
    /// element.  The density is never guessed and a missing value is never
    /// silently read as zero mass.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `shell` is out of bounds, `gravity` is
    /// non-finite or zero, `g` or `factor` is non-finite, `g` is negative, or
    /// `density` is non-finite or negative.
    pub fn add_shell_self_weight(
        &mut self,
        shell: usize,
        density: Option<f64>,
        gravity: [f64; 3],
        g: f64,
        factor: f64,
    ) -> Result<SelfWeightStatus, FemError> {
        if shell >= self.shells.len() {
            return Err(FemError::InvalidInput(format!(
                "shell self weight references shell {shell} out of bounds (max {})",
                self.shells.len().saturating_sub(1)
            )));
        }
        validate_gravity_args(gravity, g, factor)?;
        let Some(density) = usable_density(density, "shell", shell)? else {
            return Ok(SelfWeightStatus::NoDensity);
        };
        let thickness = self.shells[shell].thickness;
        let magnitude = density * g * thickness * factor;
        self.shell_body_loads
            .push(FrameShellBodyLoad::new(shell, gravity, magnitude)?);
        Ok(SelfWeightStatus::Applied)
    }

    /// Add one solid's self weight as a body load along `gravity`.
    ///
    /// The load is `magnitude = density · g` (N/m³), with `gravity`
    /// unit-normalised into the load direction; `g` is the gravitational
    /// acceleration and `factor` the load-case self-weight multiplier.  The
    /// density rules are those of
    /// [`add_shell_self_weight`](Self::add_shell_self_weight): a missing or
    /// zero density adds nothing and returns
    /// [`SelfWeightStatus::NoDensity`].
    ///
    /// # Errors
    ///
    /// Same as [`add_shell_self_weight`](Self::add_shell_self_weight).
    pub fn add_solid_self_weight(
        &mut self,
        element: usize,
        density: Option<f64>,
        gravity: [f64; 3],
        g: f64,
        factor: f64,
    ) -> Result<SelfWeightStatus, FemError> {
        if element >= self.solids.len() {
            return Err(FemError::InvalidInput(format!(
                "solid self weight references element {element} out of bounds (max {})",
                self.solids.len().saturating_sub(1)
            )));
        }
        validate_gravity_args(gravity, g, factor)?;
        let Some(density) = usable_density(density, "solid", element)? else {
            return Ok(SelfWeightStatus::NoDensity);
        };
        let magnitude = density * g * factor;
        self.add_solid_load(element, gravity, magnitude)?;
        Ok(SelfWeightStatus::Applied)
    }

    /// Recover membrane/bending fields for every shell element from a solved
    /// result.
    ///
    /// The 24 element DOF are gathered from `result.displacements` at the
    /// shell's nodes (`6·node + d`) and passed to
    /// [`shell::element_stress_global`].  Results are returned in model shell
    /// order, parallel to [`Self::shells`].
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `result` was not produced by a model with
    /// the same node count; [`FemError::InvalidModel`] for degenerate shell
    /// geometry.
    pub fn shell_stresses(
        &self,
        result: &FrameAnalysisResult3D,
    ) -> Result<Vec<ShellElementStress>, FemError> {
        if result.n_nodes != self.n_nodes() || result.displacements.len() != self.n_dof() {
            return Err(FemError::InvalidInput(format!(
                "result has {} nodes / {} DOF, but this model has {} nodes / {} DOF",
                result.n_nodes,
                result.displacements.len(),
                self.n_nodes(),
                self.n_dof()
            )));
        }
        let mut stresses = Vec::with_capacity(self.shells.len());
        for elem in &self.shells {
            let coords = self.shell_coords(&elem.nodes);
            let mut u_e = [0.0_f64; 24];
            for (i, &n) in elem.nodes.iter().enumerate() {
                for d in 0..6 {
                    u_e[6 * i + d] = result.displacements[self.dof_index(n, d)];
                }
            }
            stresses.push(shell::element_stress_global(elem, &coords, &u_e)?);
        }
        Ok(stresses)
    }

    // --- Solid continuum elements -------------------------------------------

    /// Number of solid elements.
    pub fn n_solids(&self) -> usize {
        self.solids.len()
    }

    /// Borrow the solid element at `idx`, or `None` if out of bounds.
    pub fn solid(&self, idx: usize) -> Option<&SolidElement> {
        self.solids.get(idx)
    }

    /// The solid elements, in insertion order.
    pub fn solids(&self) -> &[SolidElement] {
        &self.solids
    }

    /// The model's solid body loads, in insertion order.
    pub fn solid_loads(&self) -> &[FrameSolidLoad] {
        &self.solid_loads
    }

    /// Global coordinates of a solid element's nodes, in element order.
    fn solid_coords(&self, elem: &SolidElement) -> Vec<[f64; 3]> {
        elem.nodes()
            .iter()
            .map(|&n| [self.nodes[n].x, self.nodes[n].y, self.nodes[n].z])
            .collect()
    }

    /// Add a 4-node tetrahedron (`Tet4`) solid element.
    ///
    /// The element needs only the three **translations** of each node, so a
    /// node claimed by solids (and by nothing else) carries 3 DOFs; a node a
    /// member/shell/spring already uses keeps its 6 DOFs and the solid simply
    /// scatters into the translational subset (see
    /// [`add_member`](Self::add_member) for the opposite order, which is a DOF
    /// conflict).
    ///
    /// # Validation
    ///
    /// Node indices must exist and be distinct, and the geometry must be
    /// non-degenerate with a **positive** volume (a right-handed node order);
    /// an inverted or flat tetrahedron is rejected.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an out-of-range or repeated node index,
    /// or a degenerate / inverted element; [`FemError::InvalidInput`] for an
    /// invalid material.
    pub fn add_solid_tet4(
        &mut self,
        nodes: [usize; 4],
        material: SolidMaterial,
    ) -> Result<usize, FemError> {
        self.add_solid(SolidElement::Tet4 { nodes, material }, "Tet4")
    }

    /// Add an 8-node hexahedron (`Hex8`) solid element.
    ///
    /// Node order follows the [`solid`](crate::solid) module convention: the
    /// bottom face counter-clockwise, then the top face in the same order.
    /// DOF sharing follows [`add_solid_tet4`](Self::add_solid_tet4).
    ///
    /// # Validation
    ///
    /// Node indices must exist and be distinct, and the element must not be
    /// inverted: the Jacobian has to be positive at all eight 2×2×2 Gauss
    /// points.
    ///
    /// # Errors
    ///
    /// Same as [`add_solid_tet4`](Self::add_solid_tet4).
    pub fn add_solid_hex8(
        &mut self,
        nodes: [usize; 8],
        material: SolidMaterial,
    ) -> Result<usize, FemError> {
        self.add_solid(SolidElement::Hex8 { nodes, material }, "Hex8")
    }

    fn add_solid(&mut self, elem: SolidElement, kind: &str) -> Result<usize, FemError> {
        for (i, &a) in elem.nodes().iter().enumerate() {
            if a >= self.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "{kind} references node {a}, but only {} nodes exist",
                    self.nodes.len()
                )));
            }
            if elem.nodes()[i + 1..].contains(&a) {
                return Err(FemError::InvalidModel(format!(
                    "{kind} has a repeated node index {a}"
                )));
            }
        }
        let coords = self.solid_coords(&elem);
        solid::validate_element_geometry(&elem, &coords)?;
        for &n in elem.nodes() {
            self.claim_node_solid(n);
        }
        self.solids.push(elem);
        Ok(self.solids.len() - 1)
    }

    /// Add a uniform body load (N/m³) along `direction` on solid element
    /// `element`.
    ///
    /// `direction` is unit-normalised here, so a stored
    /// [`FrameSolidLoad`] always carries a unit vector; `magnitude` is the
    /// force per unit volume.  The consistent nodal loads
    /// (`f_e[3·i + k] = magnitude · direction[k] · ∫ N_i dV`, 2×2×2 Gauss for
    /// `Hex8` and the exact one-point rule for `Tet4`) are formed at assembly
    /// time by [`solid::element_body_load`], so a prepared case and a direct
    /// solve agree.  Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `element` is out of bounds, `magnitude`
    /// or a direction component is non-finite, or `direction` is a zero
    /// vector.
    pub fn add_solid_load(
        &mut self,
        element: usize,
        direction: [f64; 3],
        magnitude: f64,
    ) -> Result<(), FemError> {
        if element >= self.solids.len() {
            return Err(FemError::InvalidInput(format!(
                "solid load references element {element} out of bounds (max {})",
                self.solids.len().saturating_sub(1)
            )));
        }
        if !magnitude.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "solid load magnitude must be finite, got {magnitude}"
            )));
        }
        for (k, &c) in direction.iter().enumerate() {
            if !c.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "solid load direction component {k} must be finite, got {c}"
                )));
            }
        }
        let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
        if norm == 0.0 {
            return Err(FemError::InvalidInput(
                "solid load direction must be a non-zero vector".to_string(),
            ));
        }
        let unit = [
            direction[0] / norm,
            direction[1] / norm,
            direction[2] / norm,
        ];
        self.solid_loads.push(FrameSolidLoad {
            element,
            direction: unit,
            magnitude,
        });
        Ok(())
    }

    /// Recover the stress field for every solid element from a solved result.
    ///
    /// Each element's `3 · n_nodes` translations are gathered from
    /// `result.displacements` at the element's nodes (`6·node + d`, the
    /// result layout) and passed to [`solid::element_stress_global`].  Results
    /// are returned in model solid order, parallel to [`Self::solids`].
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `result` was not produced by a model with
    /// the same node count; [`FemError::InvalidModel`] for degenerate element
    /// geometry.
    pub fn solid_stresses(
        &self,
        result: &FrameAnalysisResult3D,
    ) -> Result<Vec<SolidElementStress>, FemError> {
        if result.n_nodes != self.n_nodes() || result.displacements.len() != self.n_dof() {
            return Err(FemError::InvalidInput(format!(
                "result has {} nodes / {} DOF, but this model has {} nodes / {} DOF",
                result.n_nodes,
                result.displacements.len(),
                self.n_nodes(),
                self.n_dof()
            )));
        }
        let mut stresses = Vec::with_capacity(self.solids.len());
        for elem in &self.solids {
            let coords = self.solid_coords(elem);
            let mut u_e = Vec::with_capacity(3 * elem.n_nodes());
            for &n in elem.nodes() {
                for d in 0..3 {
                    u_e.push(result.displacements[self.dof_index(n, d)]);
                }
            }
            stresses.push(solid::element_stress_global(elem, &coords, &u_e)?);
        }
        Ok(stresses)
    }

    /// System indices of a solid element's DOFs (translations only), in
    /// element order: `[3·i, 3·i+1, 3·i+2]` gathered through the `DofMap`.
    fn solid_dof_indices(&self, elem: &SolidElement, map: &DofMap) -> Vec<usize> {
        elem.nodes()
            .iter()
            .flat_map(|&n| (0..TRANSLATIONS_ONLY_NODE_DOFS).map(move |d| map.index(n, d)))
            .collect()
    }

    /// Solver-boundary DOF-conflict check: every 6-DOF element (member, shell,
    /// spring) must scatter into nodes that carry all six DOFs.
    ///
    /// The `add_*` methods already refuse a member or shell on a node a solid
    /// has claimed as translations-only; this pass is defense-in-depth so no
    /// future path can silently drop an element's rotational coupling.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] naming the element and the offending node.
    fn validate_element_dofs(&self, map: &DofMap) -> Result<(), FemError> {
        let check = |what: &str, nodes: &[usize]| -> Result<(), FemError> {
            for &n in nodes {
                for d in 0..FULL_NODE_DOFS {
                    if !map.has_dof(n, d) {
                        return Err(FemError::InvalidModel(format!(
                            "DOF conflict: {what} references node {n}, which carries {} \
                             DOFs (translations only, claimed by a solid element); the \
                             element needs the node's rotational DOFs and would silently \
                             lose its rotational coupling",
                            map.node_dof_count(n)
                        )));
                    }
                }
            }
            Ok(())
        };
        for (idx, m) in self.members.iter().enumerate() {
            check(&format!("member {idx}"), &[m.node_i, m.node_j])?;
        }
        for (idx, s) in self.shells.iter().enumerate() {
            check(&format!("shell {idx}"), &s.nodes)?;
        }
        for (idx, s) in self.springs.iter().enumerate() {
            check(&format!("spring {idx}"), &[s.node_i, s.node_j])?;
        }
        Ok(())
    }

    /// Add a two-node elastic link between `node_i` and `node_j`.
    ///
    /// `ref_vec` defines the local transverse axes; use `[0.0, 0.0, 1.0]` when
    /// the link is not parallel to global Z.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if a node is out of range;
    /// [`FemError::InvalidModel`] if `node_i == node_j`;
    /// [`FemError::InvalidInput`] for an invalid stiffness.
    pub fn add_spring(
        &mut self,
        node_i: usize,
        node_j: usize,
        stiffness: SpringStiffness,
        ref_vec: [f64; 3],
    ) -> Result<usize, FemError> {
        if node_i >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "spring node_i {node_i} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if node_j >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "spring node_j {node_j} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if node_i == node_j {
            return Err(FemError::InvalidModel(
                "spring element needs two distinct nodes".to_string(),
            ));
        }
        let d = stiffness.diagonal();
        for (i, &v) in d.iter().enumerate() {
            if !v.is_finite() || v < 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "spring stiffness component {i} must be finite and non-negative, got {v}"
                )));
            }
        }
        if d.iter().all(|&v| v == 0.0) {
            return Err(FemError::InvalidInput(
                "spring must have at least one non-zero stiffness".to_string(),
            ));
        }
        // A spring is an elastic link ("soft bolt"): unlike a member or a
        // shell it may be attached to a node a solid has claimed.  The node
        // then carries 6 DOFs, and the pivot-based singularity check in
        // `crate::singularity` verifies that the rotations are actually held.
        self.node_dof_claims[node_i] = NodeDofClaim::Full;
        self.node_dof_claims[node_j] = NodeDofClaim::Full;
        self.springs.push(FrameSpring {
            node_i,
            node_j,
            stiffness,
            ref_vec,
        });
        Ok(self.springs.len() - 1)
    }

    /// Add a grounded spring of `stiffness` on `dof` (0–5) of `node`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] for a bad DOF or stiffness.
    pub fn add_ground_spring(
        &mut self,
        node: usize,
        dof: usize,
        stiffness: f64,
    ) -> Result<usize, FemError> {
        if node >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "ground-spring node {node} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if dof > 5 {
            return Err(FemError::InvalidInput(format!(
                "dof must be 0..=5, got {dof}"
            )));
        }
        self.require_existing_dof(node, dof, "ground spring")?;
        if !stiffness.is_finite() || stiffness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "ground-spring stiffness must be finite and positive, got {stiffness}"
            )));
        }
        self.ground_springs.push((node, dof, stiffness));
        Ok(self.ground_springs.len() - 1)
    }

    /// Add a node at `(x, y, z)` and return its index.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if any coordinate is non-finite.
    pub fn add_node(&mut self, x: f64, y: f64, z: f64) -> Result<usize, FemError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node coordinates must be finite, got ({x}, {y}, {z})"
            )));
        }
        let id = self.nodes.len();
        self.nodes.push(FrameNode3D::new(id, x, y, z));
        self.nodal_masses.push([0.0; 3]);
        self.node_dof_claims.push(NodeDofClaim::Unset);
        Ok(id)
    }

    /// Add a member between `node_i` and `node_j` with the given section and
    /// orientation reference vector. Returns the member index.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_i` or `node_j` is out of bounds.
    /// [`FemError::InvalidModel`] if `node_i == node_j`.
    /// [`FemError::InvalidInput`] if `ref_vec` is non-finite or zero.
    pub fn add_member(
        &mut self,
        node_i: usize,
        node_j: usize,
        section: FrameSection3D,
        ref_vec: [f64; 3],
    ) -> Result<usize, FemError> {
        let n = self.nodes.len();
        if node_i >= n {
            return Err(FemError::InvalidNode(format!(
                "node_i {node_i} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        if node_j >= n {
            return Err(FemError::InvalidNode(format!(
                "node_j {node_j} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        self.claim_node_full(node_i, &format!("member {}", self.members.len()))?;
        self.claim_node_full(node_j, &format!("member {}", self.members.len()))?;
        let element = FrameElement3D::new(node_i, node_j, section, ref_vec)?;
        let idx = self.members.len();
        self.members.push(element);
        self.member_mass_per_length.push(0.0);
        Ok(idx)
    }

    /// Add a 3D frame member with rigid end offsets.
    ///
    /// Like [`add_member`](Self::add_member) but assigns [`RigidEndOffsets3D`]
    /// to the element.  Use [`RigidEndOffsets3D::zero`] for no offset.
    ///
    /// # Errors
    ///
    /// Same as [`add_member`](Self::add_member).
    pub fn add_member_with_offsets(
        &mut self,
        node_i: usize,
        node_j: usize,
        section: FrameSection3D,
        ref_vec: [f64; 3],
        offsets: RigidEndOffsets3D,
    ) -> Result<usize, FemError> {
        let n = self.nodes.len();
        if node_i >= n {
            return Err(FemError::InvalidNode(format!(
                "node_i {node_i} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        if node_j >= n {
            return Err(FemError::InvalidNode(format!(
                "node_j {node_j} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        self.claim_node_full(node_i, &format!("member {}", self.members.len()))?;
        self.claim_node_full(node_j, &format!("member {}", self.members.len()))?;
        let element = FrameElement3D::with_releases(node_i, node_j, section, ref_vec, EndReleases3D::none())?
            .with_offsets(offsets);
        let idx = self.members.len();
        self.members.push(element);
        self.member_mass_per_length.push(0.0);
        Ok(idx)
    }

    /// Add a 3D frame member with a tapered (non-prismatic) section.
    ///
    /// `section` is the section at node i (ξ=0) and `section_j` is the
    /// section at node j (ξ=1).  Section stiffness products are linearly
    /// interpolated along the member length.
    ///
    /// # Errors
    ///
    /// Same as [`add_member`](Self::add_member).
    pub fn add_member_with_tapered_section(
        &mut self,
        node_i: usize,
        node_j: usize,
        section: FrameSection3D,
        section_j: FrameSection3D,
        ref_vec: [f64; 3],
    ) -> Result<usize, FemError> {
        let n = self.nodes.len();
        if node_i >= n {
            return Err(FemError::InvalidNode(format!(
                "node_i {node_i} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        if node_j >= n {
            return Err(FemError::InvalidNode(format!(
                "node_j {node_j} out of bounds (max {})",
                n.saturating_sub(1)
            )));
        }
        self.claim_node_full(node_i, &format!("member {}", self.members.len()))?;
        self.claim_node_full(node_j, &format!("member {}", self.members.len()))?;
        let element = FrameElement3D::new(node_i, node_j, section, ref_vec)?
            .with_tapered_section(section_j);
        let idx = self.members.len();
        self.members.push(element);
        self.member_mass_per_length.push(0.0);
        Ok(idx)
    }

    /// Set the rotational end releases of member `member_idx`.
    ///
    /// See [`EndReleases3D`]: a released rotation transmits no moment at that
    /// end (a pin), applied by static condensation of the element stiffness.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    pub fn set_member_releases(
        &mut self,
        member_idx: usize,
        releases: EndReleases3D,
    ) -> Result<(), FemError> {
        let max = self.members.len().saturating_sub(1);
        if member_idx > max {
            return Err(FemError::InvalidMember(format!(
                "member {member_idx} out of bounds (max {max})"
            )));
        }
        self.members[member_idx].set_releases(releases);
        Ok(())
    }

    /// Rotational end releases of member `member_idx`, or `None` if out of
    /// bounds.
    pub fn member_releases(&self, member_idx: usize) -> Option<EndReleases3D> {
        self.members.get(member_idx).map(|m| m.releases())
    }

    /// Set the rigid end offsets of member `member_idx`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    pub fn set_member_offsets(
        &mut self,
        member_idx: usize,
        offsets: RigidEndOffsets3D,
    ) -> Result<(), FemError> {
        let max = self.members.len().saturating_sub(1);
        if member_idx > max {
            return Err(FemError::InvalidMember(format!(
                "member {member_idx} out of bounds (max {max})"
            )));
        }
        self.members[member_idx].set_offsets(offsets);
        Ok(())
    }

    /// Rigid end offsets of member `member_idx`, or `None` if out of bounds.
    pub fn member_offsets(&self, member_idx: usize) -> Option<RigidEndOffsets3D> {
        self.members.get(member_idx).map(|m| m.offsets())
    }

    // --- Per-node DOF sets -------------------------------------------------

    /// Claim `node` for a 6-DOF element (frame member or flat shell).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] — the **DOF conflict** — if a solid element
    /// has already claimed the node as translations-only: the 6-DOF element
    /// would silently lose its rotational coupling.
    fn claim_node_full(&mut self, node: usize, what: &str) -> Result<(), FemError> {
        if self.node_dof_claims[node] == NodeDofClaim::Solid {
            return Err(FemError::InvalidModel(format!(
                "DOF conflict: {what} references node {node}, which carries 3 DOFs \
                 (translations only, claimed by a solid element); a frame member / \
                 shell needs the node's rotational DOFs and would silently lose its \
                 rotational coupling — add the 6-DOF element before the solid, or do \
                 not share the node with the solid region"
            )));
        }
        self.node_dof_claims[node] = NodeDofClaim::Full;
        Ok(())
    }

    /// Claim `node` for a 3-DOF solid element.  A node a 6-DOF element already
    /// uses stays full (the element union is 6 DOFs; the solid scatters into
    /// the translational subset).
    fn claim_node_solid(&mut self, node: usize) {
        if self.node_dof_claims[node] != NodeDofClaim::Full {
            self.node_dof_claims[node] = NodeDofClaim::Solid;
        }
    }

    /// Verify that `(node, dof)` exists before a load / constraint uses it.
    ///
    /// Rotational DOFs of a translations-only node do not exist, so a moment,
    /// a rotational restraint or a rotational ground spring there is rejected
    /// instead of being silently dropped.
    fn require_existing_dof(&self, node: usize, dof: usize, what: &str) -> Result<(), FemError> {
        if self.node_dof_claims[node] == NodeDofClaim::Solid && dof >= TRANSLATIONS_ONLY_NODE_DOFS {
            return Err(FemError::InvalidInput(format!(
                "{what} uses node {node}, DOF {} (rotation), but the node carries 3 DOFs \
                 (translations only, claimed by a solid element): that rotational DOF \
                 does not exist",
                Dof3D::ALL[dof].name()
            )));
        }
        Ok(())
    }

    /// The DOF set carried by `node`, or `None` if out of range.
    ///
    /// [`NodeDofSet::TranslationsOnly`] means the node is claimed by solid
    /// elements and nothing else; see the
    /// [`dofmap`](crate::dofmap) module for the rules.
    pub fn node_dof_set(&self, node: usize) -> Option<NodeDofSet> {
        self.node_dof_claims.get(node).map(|c| match c {
            NodeDofClaim::Solid => NodeDofSet::TranslationsOnly,
            NodeDofClaim::Unset | NodeDofClaim::Full => NodeDofSet::Full,
        })
    }

    /// The model's [`DofMap`]: `(node, dof) → global equation index`.
    ///
    /// The map is the identity `6·node + dof` whenever no node is
    /// translations-only (every model without solids), and a deterministic
    /// compaction otherwise.  It is a pure function of the model's element
    /// and node sets, so repeated calls return equal maps.
    pub fn dof_map(&self) -> DofMap {
        let sets: Vec<NodeDofSet> = (0..self.nodes.len())
            .map(|n| self.node_dof_set(n).unwrap_or(NodeDofSet::Full))
            .collect();
        DofMap::from_sets(&sets)
    }

    /// Total number of DOFs in the **result** layout: `6 · n_nodes`.
    ///
    /// This is the length of [`FrameAnalysisResult3D::displacements`] and
    /// [`FrameAnalysisResult3D::reactions`].  The *system* solved internally
    /// may be smaller when the model has translations-only nodes — its size is
    /// [`DofMap::n_global`](crate::DofMap::n_global) of [`dof_map`](Self::dof_map).
    pub fn n_dof(&self) -> usize {
        self.nodes.len() * FULL_NODE_DOFS
    }

    /// Set the distributed mass per unit length (ρ·A) of member `member_idx`.
    ///
    /// This feeds the lumped mass matrix used by [`modal`](Self::modal); it
    /// does not affect static analysis.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds;
    /// [`FemError::InvalidInput`] if `mass_per_length` is not finite or is
    /// negative.
    pub fn set_member_mass_per_length(
        &mut self,
        member_idx: usize,
        mass_per_length: f64,
    ) -> Result<(), FemError> {
        if member_idx >= self.members.len() {
            return Err(FemError::InvalidMember(format!(
                "member {member_idx} out of bounds (max {})",
                self.members.len().saturating_sub(1)
            )));
        }
        if !mass_per_length.is_finite() || mass_per_length < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "mass per length must be finite and non-negative, got {mass_per_length}"
            )));
        }
        self.member_mass_per_length[member_idx] = mass_per_length;
        Ok(())
    }

    /// Distributed mass per unit length of member `member_idx`, or `None` if
    /// out of bounds.
    pub fn member_mass_per_length(&self, member_idx: usize) -> Option<f64> {
        self.member_mass_per_length.get(member_idx).copied()
    }

    /// Add a point mass at `node_idx`, equal in all three translation
    /// directions.  Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds;
    /// [`FemError::InvalidInput`] if `mass` is not finite or is negative.
    pub fn add_nodal_mass(&mut self, node_idx: usize, mass: f64) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "node index {node_idx} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if !mass.is_finite() || mass < 0.0 {
            return Err(FemError::InvalidInput(format!(
                "nodal mass must be finite and non-negative, got {mass}"
            )));
        }
        for d in 0..3 {
            self.nodal_masses[node_idx][d] += mass;
        }
        Ok(())
    }

    /// The extra point mass `[mx, my, mz]` at `node_idx`, or `None` if out of
    /// bounds.
    pub fn nodal_mass(&self, node_idx: usize) -> Option<[f64; 3]> {
        self.nodal_masses.get(node_idx).copied()
    }

    /// Restrained-DOF mask (`true` = fixed), indexed by global DOF.
    pub(crate) fn restrained_dof_mask(&self) -> Vec<bool> {
        let mut mask = vec![false; self.n_dof()];
        for &(node_idx, dof, _) in &self.fixed_dofs {
            mask[self.dof_index(node_idx, dof)] = true;
        }
        mask
    }

    /// Distributed-mass-per-length vector (parallel to `members`).
    pub(crate) fn member_mass_per_lengths(&self) -> &[f64] {
        &self.member_mass_per_length
    }

    /// Per-node extra point masses (parallel to `nodes`).
    pub(crate) fn nodal_masses(&self) -> &[[f64; 3]] {
        &self.nodal_masses
    }

    /// Natural-frequency (modal) analysis.
    ///
    /// Assembles the lumped mass matrix from
    /// [`set_member_mass_per_length`](Self::set_member_mass_per_length) and
    /// [`add_nodal_mass`](Self::add_nodal_mass), statically condenses the
    /// massless rotational DOFs, and returns the lowest `n_modes` mass-normalised
    /// mode shapes.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty model or a singular condensed
    /// system; [`FemError::InvalidInput`] if `n_modes` is zero or exceeds the
    /// number of dynamic (mass-carrying) free DOF.
    pub fn modal(&self, n_modes: usize) -> Result<crate::modal::ModalResult3D, FemError> {
        crate::modal::solve_modal(self, n_modes)
    }

    /// Linear (eigenvalue) buckling analysis.
    ///
    /// Uses the model's configured loads as the reference load case, recovers
    /// the member axial forces from a static solution, and returns the lowest
    /// `n_modes` critical load factors and buckling mode shapes.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty model, an unstable stiffness, or
    /// a reference state with no compressive force; [`FemError::InvalidInput`]
    /// if `n_modes` is zero.
    pub fn buckling(&self, n_modes: usize) -> Result<crate::buckling::BucklingResult3D, FemError> {
        crate::buckling::solve_buckling(self, n_modes)
    }

    /// P-Delta (geometric stiffness) analysis.
    ///
    /// Performs a single-pass linear P-Delta: solves the reference static
    /// problem, extracts member axial forces, builds the geometric stiffness
    /// `K_g`, and re-solves `(K + K_g)·u = f`. See [`crate::p_delta`] for
    /// details and limitations.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if the model contains shell/solid elements
    /// or if `K + K_g` is singular (stability failure).
pub fn solve_p_delta(&self) -> Result<FrameAnalysisResult3D, FemError> {
    crate::p_delta::solve_p_delta(self)
}

/// Iterative P-Delta (geometrically nonlinear static) analysis.
///
/// Performs a fixed-point iteration that updates the geometric stiffness
/// `K_g` from the latest displacements until convergence. See
/// [`crate::p_delta::solve_p_delta_iterative`] for details.
pub fn solve_p_delta_iterative(
    &self,
    input: &crate::p_delta::PDeltaIterativeInput,
) -> Result<crate::p_delta::PDeltaIterativeResult, FemError> {
    crate::p_delta::solve_p_delta_iterative(self, input)
}

    /// Response-spectrum (modal-superposition) analysis.
    ///
    /// Runs a modal analysis with `n_modes` modes and superposes the peak modal
    /// responses under `spectrum` applied in `direction`, using `combination`.
    ///
    /// # Errors
    ///
    /// See [`crate::response_spectrum::solve_response_spectrum`].
    pub fn response_spectrum(
        &self,
        direction: &crate::response_spectrum::ExcitationDirection,
        spectrum: &crate::response_spectrum::ResponseSpectrum,
        combination: crate::response_spectrum::ModalCombination,
        n_modes: usize,
    ) -> Result<crate::response_spectrum::ResponseSpectrumResult3D, FemError> {
        crate::response_spectrum::solve_response_spectrum(
            self,
            direction,
            spectrum,
            combination,
            n_modes,
        )
    }

    /// Apply a nodal force `(fx, fy, fz)` and moments `(mx, my, mz)` at
    /// `node_idx` in **global** coordinates.
    ///
    /// Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if any component is non-finite.
    #[allow(clippy::too_many_arguments)]
    pub fn add_nodal_load(
        &mut self,
        node_idx: usize,
        fx: f64,
        fy: f64,
        fz: f64,
        mx: f64,
        my: f64,
        mz: f64,
    ) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "node index {node_idx} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        for (label, val) in [
            ("fx", fx),
            ("fy", fy),
            ("fz", fz),
            ("mx", mx),
            ("my", my),
            ("mz", mz),
        ] {
            if !val.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "nodal load {label} must be finite, got {val}"
                )));
            }
        }
        // A moment needs a rotational DOF: reject it on a translations-only
        // (solid) node instead of silently dropping it.  Zero moments are
        // inert and need no DOF.
        for (d, m) in [(3, mx), (4, my), (5, mz)] {
            if m != 0.0 {
                self.require_existing_dof(node_idx, d, "nodal moment")?;
            }
        }
        self.nodal_forces.push((node_idx, 0, fx));
        self.nodal_forces.push((node_idx, 1, fy));
        self.nodal_forces.push((node_idx, 2, fz));
        self.nodal_forces.push((node_idx, 3, mx));
        self.nodal_forces.push((node_idx, 4, my));
        self.nodal_forces.push((node_idx, 5, mz));
        Ok(())
    }

    /// Restrain a single DOF of a node to a prescribed `value` (usually 0.0).
    ///
    /// # Duplicate constraints
    ///
    /// If the same `(node_idx, dof)` is constrained again with the **same**
    /// value, the call is a no-op (idempotent). If the value **differs**, an
    /// [`FemError::InvalidInput`] is returned to prevent contradictory
    /// constraints.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `value` is non-finite or conflicts with
    /// an existing constraint on the same DOF.
    pub fn fix_dof(&mut self, node_idx: usize, dof: Dof3D, value: f64) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "node index {node_idx} out of bounds (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "prescribed value must be finite, got {value}"
            )));
        }
        let dof_idx = dof.index();
        self.require_existing_dof(node_idx, dof_idx, "prescribed displacement")?;
        for &(n, d, v) in &self.fixed_dofs {
            if n == node_idx && d == dof_idx {
                if v == value {
                    return Ok(());
                }
                return Err(FemError::InvalidInput(format!(
                    "conflicting constraint at node {node_idx}, dof {}: \
                     existing value {v}, new value {value}",
                    dof.name()
                )));
            }
        }
        self.fixed_dofs.push((node_idx, dof_idx, value));
        Ok(())
    }

    /// Fix all 6 DOFs of a node to zero (fully built-in support).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    pub fn fix_node(&mut self, node_idx: usize) -> Result<(), FemError> {
        for dof in Dof3D::ALL {
            self.fix_dof(node_idx, dof, 0.0)?;
        }
        Ok(())
    }

    /// Pin a node: restrain all 3 translations to zero, rotations free.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    pub fn pin_node(&mut self, node_idx: usize) -> Result<(), FemError> {
        self.fix_dof(node_idx, Dof3D::Ux, 0.0)?;
        self.fix_dof(node_idx, Dof3D::Uy, 0.0)?;
        self.fix_dof(node_idx, Dof3D::Uz, 0.0)
    }

    // --- Member loads -------------------------------------------------------

    /// Add a uniform distributed axial force (local x) to a member.
    ///
    /// `q_x` is in N/m, positive in local +x. Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `q_x` is non-finite.
    pub fn add_uniform_axial(&mut self, member_idx: usize, q_x: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[q_x])?;
        self.member_loads
            .push(FrameMemberLoad::UniformAxial { member_idx, q_x });
        Ok(())
    }

    /// Add a uniform distributed transverse force (local y) to a member.
    ///
    /// `q_y` is in N/m, positive in local +y. Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `q_y` is non-finite.
    pub fn add_uniform_y(&mut self, member_idx: usize, q_y: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[q_y])?;
        self.member_loads
            .push(FrameMemberLoad::UniformY { member_idx, q_y });
        Ok(())
    }

    /// Add a uniform distributed transverse force (local z) to a member.
    ///
    /// `q_z` is in N/m, positive in local +z. Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `q_z` is non-finite.
    pub fn add_uniform_z(&mut self, member_idx: usize, q_z: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[q_z])?;
        self.member_loads
            .push(FrameMemberLoad::UniformZ { member_idx, q_z });
        Ok(())
    }

    /// Add a linearly varying distributed transverse force (local y).
    ///
    /// `q_i` at node i (x=0), `q_j` at node j (x=L), in N/m. Multiple calls
    /// accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if any intensity is non-finite.
    pub fn add_linear_y(&mut self, member_idx: usize, q_i: f64, q_j: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[q_i, q_j])?;
        self.member_loads.push(FrameMemberLoad::LinearY {
            member_idx,
            q_i,
            q_j,
        });
        Ok(())
    }

    /// Add a linearly varying distributed transverse force (local z).
    ///
    /// `q_i` at node i (x=0), `q_j` at node j (x=L), in N/m. Multiple calls
    /// accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if any intensity is non-finite.
    pub fn add_linear_z(&mut self, member_idx: usize, q_i: f64, q_j: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[q_i, q_j])?;
        self.member_loads.push(FrameMemberLoad::LinearZ {
            member_idx,
            q_i,
            q_j,
        });
        Ok(())
    }

    /// Add a concentrated force at an arbitrary position along a member.
    ///
    /// `xi` is the nondimensional position ∈ [0, 1] (0 = node i, 1 = node j).
    /// `f_x`, `f_y`, `f_z` are force components in **local** coordinates (N).
    /// Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `xi` is outside [0, 1] or any force
    /// component is non-finite.
    pub fn add_point_load(
        &mut self,
        member_idx: usize,
        xi: f64,
        f_x: f64,
        f_y: f64,
        f_z: f64,
    ) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[xi, f_x, f_y, f_z])?;
        if !(0.0..=1.0).contains(&xi) {
            return Err(FemError::InvalidInput(format!(
                "point load position xi must be in [0, 1], got {xi}"
            )));
        }
        self.member_loads.push(FrameMemberLoad::PointLoad {
            member_idx,
            xi,
            f_x,
            f_y,
            f_z,
        });
        Ok(())
    }

    /// Add a uniform temperature change and/or through-depth gradients to a
    /// member.
    ///
    /// `delta_t` is a uniform temperature change (K, positive = heating).
    /// `grad_y = dT/dy` and `grad_z = dT/dz` are temperature gradients (K/m)
    /// that bend the member about its local z and y axes respectively. The
    /// section's [`FrameSection3D::alpha`] supplies the expansion coefficient.
    /// Multiple calls accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if any value is non-finite.
    pub fn add_member_temperature(
        &mut self,
        member_idx: usize,
        delta_t: f64,
        grad_y: f64,
        grad_z: f64,
    ) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[delta_t, grad_y, grad_z])?;
        self.member_loads.push(FrameMemberLoad::Temperature {
            member_idx,
            delta_t,
            grad_y,
            grad_z,
        });
        Ok(())
    }

    /// Add a member prestress (initial axial force, tension positive).
    ///
    /// `force` is in N; positive values tension the member. Multiple calls
    /// accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::InvalidInput`] if `force` is non-finite.
    pub fn add_member_prestress(&mut self, member_idx: usize, force: f64) -> Result<(), FemError> {
        self.validate_member_load(member_idx, &[force])?;
        self.member_loads
            .push(FrameMemberLoad::Prestress { member_idx, force });
        Ok(())
    }

    /// Add an already-built [`FrameMemberLoad`] verbatim.
    ///
    /// Useful for replaying a
    /// [`FrameLoadCase3D`](crate::loadcase3d::FrameLoadCase3D) onto a model
    /// (for example to cross-check a prepared analysis against a direct
    /// [`solve`](Self::solve)).  Multiple calls accumulate, exactly like the
    /// typed `add_*` load methods.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if the load's member index is out of
    /// bounds; [`FemError::InvalidInput`] if any load parameter is non-finite
    /// or a point-load position is outside `[0, 1]`.
    pub fn add_member_load(&mut self, load: FrameMemberLoad) -> Result<(), FemError> {
        let member_idx = load.member_idx();
        load.validate_finite()?;
        if member_idx >= self.members.len() {
            return Err(FemError::InvalidMember(format!(
                "member index {member_idx} out of bounds (max {})",
                self.members.len().saturating_sub(1)
            )));
        }
        if let FrameMemberLoad::PointLoad { xi, .. } = load {
            if !(0.0..=1.0).contains(&xi) {
                return Err(FemError::InvalidInput(format!(
                    "point load position xi must be in [0, 1], got {xi}"
                )));
            }
        }
        self.member_loads.push(load);
        Ok(())
    }

    fn validate_member_load(&self, member_idx: usize, intensities: &[f64]) -> Result<(), FemError> {
        if member_idx >= self.members.len() {
            return Err(FemError::InvalidMember(format!(
                "member index {member_idx} out of bounds (max {})",
                self.members.len().saturating_sub(1)
            )));
        }
        for &q in intensities {
            if !q.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "load intensity must be finite, got {q}"
                )));
            }
        }
        Ok(())
    }

    /// Assemble the global right-hand side for an arbitrary set of loads.
    ///
    /// Returns `(f_global, member_equiv_loads)` where the second element is
    /// the per-member **local** equivalent nodal load vector, needed for
    /// end-force recovery (`f_local = K_local·u_local − f_eq_local`).
    ///
    /// This is the single implementation of load-to-RHS assembly.  It is used
    /// both by [`FrameSolver3D::from_model`] (which passes the model's own
    /// loads) and by
    /// [`PreparedFrameAnalysis3D::solve_case`] (which passes a
    /// [`FrameLoadCase3D`](crate::loadcase3d::FrameLoadCase3D)'s loads), so a
    /// prepared solve cannot silently diverge from a direct solve.
    ///
    /// `f_global` is in the **system layout** of `map` ([`DofMap`]): the
    /// compacted numbering, which is `6·node + dof` for every model without
    /// translations-only nodes.
    ///
    /// Shell pressure loads are converted with
    /// [`shell::element_pressure_load`] and scattered onto the shared
    /// translational DOF: `f_e[i] = ∫ N_i q dA` along the element normal,
    /// rotations zero.  Shell **body** loads use the same quadrature with an
    /// explicit global direction ([`shell::element_body_load`]):
    /// `f_e[k] = magnitude · direction[k] · ∫ N_i dA`.  Solid body loads are
    /// converted with [`solid::element_body_load`]:
    /// `f_e[3·i + k] = magnitude · direction[k] · ∫ N_i dV`
    /// (2×2×2 Gauss for `Hex8`, the exact one-point rule for `Tet4`), scattered
    /// onto the translations.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if a load references a member that does not
    /// exist; [`FemError::InvalidInput`] if a shell or solid load references an
    /// element that does not exist, a load value is non-finite, a load
    /// references a DOF the node does not carry (a moment on a
    /// translations-only node), or a condensed / consistent equivalent load is
    /// non-finite.
    pub(crate) fn assemble_load_vector(
        &self,
        nodal_forces: &[(usize, usize, f64)],
        member_loads: &[FrameMemberLoad],
        shell_loads: &[FrameShellLoad],
        shell_body_loads: &[FrameShellBodyLoad],
        solid_loads: &[FrameSolidLoad],
        map: &DofMap,
    ) -> Result<(Vec<f64>, Vec<[f64; 12]>), FemError> {
        let n_dof = map.n_global();

        // Assemble global load vector
        let mut f_global = vec![0.0; n_dof];
        for &(node_idx, dof, value) in nodal_forces {
            if dof >= FULL_NODE_DOFS {
                return Err(FemError::InvalidInput(format!(
                    "nodal load at node {node_idx} has dof {dof}, expected 0..=5"
                )));
            }
            if !map.has_dof(node_idx, dof) {
                // A zero load is inert: `add_nodal_load` records all six
                // components, so a translations-only node legitimately carries
                // `(node, rx..rz, 0.0)` entries.  Only a **non-zero** moment on
                // a solid node is a modelling error.
                if value != 0.0 {
                    return Err(FemError::InvalidInput(format!(
                        "nodal load at node {node_idx}, DOF {dof} ({}): the node carries {} \
                         DOFs (translations only, claimed by a solid element) — a moment \
                         cannot be applied to a solid node",
                        Dof3D::ALL[dof].name(),
                        map.node_dof_count(node_idx)
                    )));
                }
                continue;
            }
            f_global[map.index(node_idx, dof)] += value;
        }

        // Compute equivalent nodal loads for member loads and add to global RHS.
        // Also store per-member local equivalent loads for end-force recovery.
        let mut member_equiv_loads = vec![[0.0f64; 12]; self.members.len()];
        for load in member_loads {
            let mid = load.member_idx();
            if mid >= self.members.len() {
                return Err(FemError::InvalidMember(format!(
                    "member load references member {mid} out of bounds (max {})",
                    self.members.len().saturating_sub(1)
                )));
            }
            let m = &self.members[mid];
            let pi = self.nodes[m.node_i].coords();
            let pj = self.nodes[m.node_j].coords();
            let T = m.transformation_matrix(pi, pj)?;
            let C = m.offset_transformation_matrix();

            // Use flexible-end positions for length-dependent calculations.
            let (x_hat, y_hat, z_hat) = m.local_axes(pi, pj)?;
            let off_i = m.offsets.start;
            let off_j = m.offsets.end;
            let pi_flex = (
                pi.0 + x_hat[0] * off_i[0] + y_hat[0] * off_i[1] + z_hat[0] * off_i[2],
                pi.1 + x_hat[1] * off_i[0] + y_hat[1] * off_i[1] + z_hat[1] * off_i[2],
                pi.2 + x_hat[2] * off_i[0] + y_hat[2] * off_i[1] + z_hat[2] * off_i[2],
            );
            let pj_flex = (
                pj.0 + x_hat[0] * off_j[0] + y_hat[0] * off_j[1] + z_hat[0] * off_j[2],
                pj.1 + x_hat[1] * off_j[0] + y_hat[1] * off_j[1] + z_hat[1] * off_j[2],
                pj.2 + x_hat[2] * off_j[0] + y_hat[2] * off_j[1] + z_hat[2] * off_j[2],
            );
            let L_flex = m.length(pi_flex, pj_flex);
            let mut f_eq_local = load.equivalent_nodal_loads_with_section(L_flex, m.section());
            for i in 0..12 {
                if !f_eq_local[i].is_finite() {
                    return Err(FemError::InvalidInput(format!(
                        "member load on member {mid} produced non-finite \
                         equivalent load at DOF {i}: {}",
                        f_eq_local[i]
                    )));
                }
            }

            // End releases condense the consistent load vector too: the
            // released rotations pick up their share of fixed-end moments.
            if !m.releases().is_empty() {
                let k_local = m.local_stiffness(pi_flex, pj_flex)?;
                f_eq_local = m.condense_equivalent_loads(f_eq_local, &k_local);
            }

            // Accumulate local equivalent loads for end-force recovery
            for i in 0..12 {
                member_equiv_loads[mid][i] += f_eq_local[i];
            }

            // Transform to global: f_eq_global = (C·T)ᵀ · f_eq_local
            //                          = Tᵀ · Cᵀ · f_eq_local, then scatter
            // f_eq_node_local = C^T · f_eq_local (transfer flexible-end forces
            // to node-level forces through the rigid zones)
            let mut f_eq_node_local = [0.0f64; 12];
            for i in 0..12 {
                for j in 0..12 {
                    f_eq_node_local[i] += C[j][i] * f_eq_local[j];
                }
            }
            let dof_map = [
                map.index(m.node_i, 0),
                map.index(m.node_i, 1),
                map.index(m.node_i, 2),
                map.index(m.node_i, 3),
                map.index(m.node_i, 4),
                map.index(m.node_i, 5),
                map.index(m.node_j, 0),
                map.index(m.node_j, 1),
                map.index(m.node_j, 2),
                map.index(m.node_j, 3),
                map.index(m.node_j, 4),
                map.index(m.node_j, 5),
            ];
            for a in 0..12 {
                let mut f_global_a = 0.0;
                for b in 0..12 {
                    f_global_a += T[b][a] * f_eq_node_local[b];
                }
                f_global[dof_map[a]] += f_global_a;
            }
        }

        // Shell pressures: consistent nodal loads along the element normal,
        // translational DOF only.
        for load in shell_loads {
            let s = self.shells.get(load.shell).ok_or_else(|| {
                FemError::InvalidInput(format!(
                    "shell pressure references shell {} out of bounds (max {})",
                    load.shell,
                    self.shells.len().saturating_sub(1)
                ))
            })?;
            if !load.pressure.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "shell pressure on shell {} must be finite, got {}",
                    load.shell, load.pressure
                )));
            }
            let coords = self.shell_coords(&s.nodes);
            let f_e = shell::element_pressure_load(&coords, load.pressure)?;
            for (i, &node) in s.nodes.iter().enumerate() {
                for d in 0..3 {
                    f_global[map.index(node, d)] += f_e[6 * i + d];
                }
            }
        }

        // Shell body loads: same 2×2 Gauss integrals as a pressure, but along
        // an explicit global direction (self weight on a vertical wall).
        for load in shell_body_loads {
            let s = self.shells.get(load.shell).ok_or_else(|| {
                FemError::InvalidInput(format!(
                    "shell body load references shell {} out of bounds (max {})",
                    load.shell,
                    self.shells.len().saturating_sub(1)
                ))
            })?;
            if !load.magnitude.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "shell body load on shell {} must be finite, got {}",
                    load.shell, load.magnitude
                )));
            }
            let coords = self.shell_coords(&s.nodes);
            let f_e = shell::element_body_load(&coords, load.direction, load.magnitude)?;
            for (i, &node) in s.nodes.iter().enumerate() {
                for d in 0..3 {
                    f_global[map.index(node, d)] += f_e[6 * i + d];
                }
            }
        }

        // Solid body loads: consistent nodal loads through the element shape
        // functions, translational DOF only.
        for load in solid_loads {
            let elem = self.solids.get(load.element).ok_or_else(|| {
                FemError::InvalidInput(format!(
                    "solid load references element {} out of bounds (max {})",
                    load.element,
                    self.solids.len().saturating_sub(1)
                ))
            })?;
            if !load.magnitude.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "solid load on element {} must be finite, got {}",
                    load.element, load.magnitude
                )));
            }
            let coords = self.solid_coords(elem);
            let f_e = solid::element_body_load(elem, &coords, load.direction, load.magnitude)?;
            for (i, &node) in elem.nodes().iter().enumerate() {
                for d in 0..3 {
                    f_global[map.index(node, d)] += f_e[3 * i + d];
                }
            }
        }

        Ok((f_global, member_equiv_loads))
    }

    /// Global DOF index in the **result** layout: `6·node + dof`.
    ///
    /// This is the layout of [`FrameAnalysisResult3D`].  The internal system
    /// uses [`DofMap`](crate::DofMap) numbering instead, which coincides with
    /// this formula for every model without translations-only nodes.
    pub(crate) fn dof_index(&self, node_idx: usize, dof: usize) -> usize {
        node_idx * FULL_NODE_DOFS + dof
    }

    /// Solve the 3D frame model and return an owned analysis result.
    ///
    /// This is a convenience method equivalent to:
    /// ```text
    /// FrameSolver3D::from_model(&model)?.solve()
    /// ```
    ///
    /// # Errors
    ///
    /// See [`FrameSolver3D::from_model`] and [`FrameSolver3D::solve`].
    pub fn solve(&self) -> Result<FrameAnalysisResult3D, FemError> {
        FrameSolver3D::from_model(self)?.solve()
    }
}

/// Validate the shared self-weight inputs: the gravity axis, its magnitude and
/// the load-case multiplier.
fn validate_gravity_args(gravity: [f64; 3], g: f64, factor: f64) -> Result<(), FemError> {
    for (k, &c) in gravity.iter().enumerate() {
        if !c.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "gravity direction component {k} must be finite, got {c}"
            )));
        }
    }
    if gravity[0] == 0.0 && gravity[1] == 0.0 && gravity[2] == 0.0 {
        return Err(FemError::InvalidInput(
            "gravity direction must be a non-zero vector".to_string(),
        ));
    }
    if !g.is_finite() || g < 0.0 {
        return Err(FemError::InvalidInput(format!(
            "gravitational acceleration must be finite and non-negative, got {g}"
        )));
    }
    if !factor.is_finite() {
        return Err(FemError::InvalidInput(format!(
            "self-weight factor must be finite, got {factor}"
        )));
    }
    Ok(())
}

/// Resolve a material density for self weight.
///
/// `Ok(None)` means "no usable density": the element is excluded from self
/// weight and the caller reports it.  A negative or non-finite density is a
/// modelling error, not a silent exclusion.
fn usable_density(density: Option<f64>, kind: &str, index: usize) -> Result<Option<f64>, FemError> {
    match density {
        None => Ok(None),
        Some(d) if !d.is_finite() || d < 0.0 => Err(FemError::InvalidInput(format!(
            "{kind} {index}: density must be finite and non-negative, got {d}"
        ))),
        Some(0.0) => Ok(None),
        Some(d) => Ok(Some(d)),
    }
}

// ---------------------------------------------------------------------------
// Solver
// ---------------------------------------------------------------------------

/// 3D frame solver: assembles the global system, applies boundary conditions,
/// and delegates the linear solve to a `LinearSolver` backend.
///
/// The solver is immutable after construction. [`solve`](Self::solve) returns
/// an owned [`FrameAnalysisResult3D`] snapshot.
/// Master–slave affine transformation `u = T·u_i + c` for rigid links.
///
/// Built once from the model's rigid links and the fixed-DOF mask.  `T` is
/// stored as sparse rows: `trow[g]` = list of `(independent_index, coefficient)`
/// so that `u[g] = Σ coef·u_i[ia] + c[g]`.
///
/// The matrix `T` depends only on *which* DOFs are slave / fixed, not on the
/// prescribed *values*, so it is valid for every load case that does not
/// newly constrain a previously free DOF.  The known vector `c` is rebuilt
/// per solve from the current prescribed values.
#[derive(Clone)]
struct MasterSlaveTransform {
    /// Sparse transformation rows: for each global DOF `g`, the list of
    /// `(independent_dof_index, coefficient)` entries.
    trow: Vec<Vec<(usize, f64)>>,
    /// Number of independent DOFs (columns of `T`).
    n_indep: usize,
    /// `is_slave[g]` = true if global DOF `g` is a rigid-link slave.
    is_slave: Vec<bool>,
    /// Rigid-link constraints for rebuilding `c`: `(slave_global_base,
    /// master_global_base, constraint_6x6)`.  `slave_global_base` =
    /// `dof_map.index(slave_node, 0)`, similarly for master.
    links: Vec<(usize, usize, [[f64; 6]; 6])>,
}

impl MasterSlaveTransform {
    /// Build the transformation from rigid links, the DOF map, the fixed-DOF
    /// mask, and the prescribed values.
    ///
    /// Returns `None` if there are no rigid links (caller should use the
    /// existing fast path).
    fn build(
        rigid_links: &[FrameRigidLink],
        dof_map: &DofMap,
        fixed_dofs: &[bool],
        n_dof: usize,
    ) -> Option<Self> {
        if rigid_links.is_empty() {
            return None;
        }

        let mut is_slave = vec![false; n_dof];
        for link in rigid_links {
            for d in 0..6 {
                if dof_map.has_dof(link.slave, d) {
                    is_slave[dof_map.index(link.slave, d)] = true;
                }
            }
        }

        // Independent DOFs: non-slave, non-fixed.
        let mut trow: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_dof];
        let mut indep_index = vec![usize::MAX; n_dof];
        let mut indep: Vec<usize> = Vec::new();
        for g in 0..n_dof {
            if is_slave[g] || fixed_dofs[g] {
                continue;
            }
            indep_index[g] = indep.len();
            indep.push(g);
            trow[g].push((indep_index[g], 1.0));
        }

        // Slave DOFs: express via the rigid constraint.
        let mut links = Vec::with_capacity(rigid_links.len());
        for link in rigid_links {
            let cons = rigid_constraint(link.offset);
            let master_base = dof_map.index(link.master, 0);
            let slave_base = dof_map.index(link.slave, 0);
            links.push((slave_base, master_base, cons));
            for kk in 0..6 {
                if !dof_map.has_dof(link.slave, kk) {
                    continue;
                }
                let gs = slave_base + kk;
                for j in 0..6 {
                    if !dof_map.has_dof(link.master, j) {
                        continue;
                    }
                    let coef = cons[kk][j];
                    if coef == 0.0 {
                        continue;
                    }
                    let gm = master_base + j;
                    if !fixed_dofs[gm] {
                        let ia = indep_index[gm];
                        debug_assert!(
                            ia != usize::MAX,
                            "master DOF {gm} is neither slave nor fixed but has no independent index"
                        );
                        trow[gs].push((ia, coef));
                    }
                }
            }
        }

        Some(Self {
            trow,
            n_indep: indep.len(),
            is_slave,
            links,
        })
    }

    /// Rebuild the known-displacement vector `c` from the current prescribed
    /// values.
    ///
    /// - Non-slave fixed DOF: `c[g] = prescribed_value`.
    /// - Slave DOF: `c[gs] = Σ constraint[k][j] · prescribed_value[master_j]`
    ///   for each master DOF that is fixed.
    /// - All other DOFs: `c[g] = 0`.
    fn known_vector(&self, fixed_dofs: &[bool], prescribed: &[Option<f64>], n_dof: usize) -> Vec<f64> {
        let mut c = vec![0.0_f64; n_dof];
        for g in 0..n_dof {
            if fixed_dofs[g] && !self.is_slave[g] {
                c[g] = prescribed[g].unwrap_or(0.0);
            }
        }
        for &(slave_base, master_base, cons) in &self.links {
            for kk in 0..6 {
                let gs = slave_base + kk;
                if gs >= n_dof || !self.is_slave[gs] {
                    continue;
                }
                for j in 0..6 {
                    let gm = master_base + j;
                    if gm >= n_dof || !fixed_dofs[gm] {
                        continue;
                    }
                    let coef = cons[kk][j];
                    if coef == 0.0 {
                        continue;
                    }
                    c[gs] += coef * prescribed[gm].unwrap_or(0.0);
                }
            }
        }
        c
    }

    /// Build the reduced stiffness `K_red = Tᵀ·K·T` from the CSR data of `K`.
    fn reduced_stiffness(
        &self,
        k_row_ptr: &[usize],
        k_csr_cols: &[usize],
        k_csr_vals: &[f64],
    ) -> SparseMatrix {
        let n_indep = self.n_indep;
        let mut k_red = SparseMatrix::new(n_indep);
        let n_dof = self.trow.len();
        for a in 0..n_dof {
            if self.trow[a].is_empty() {
                continue;
            }
            for idx in k_row_ptr[a]..k_row_ptr[a + 1] {
                let b = k_csr_cols[idx];
                if self.trow[b].is_empty() {
                    continue;
                }
                let val = k_csr_vals[idx];
                for &(ia, ca) in &self.trow[a] {
                    for &(ib, cb) in &self.trow[b] {
                        k_red.add(ia, ib, ca * cb * val);
                    }
                }
            }
        }
        k_red.compress();
        k_red
    }

    /// Build the reduced load `f_red = Tᵀ·(f − K·c)`.
    fn reduced_load(
        &self,
        f_global: &[f64],
        kc: &[f64],
    ) -> Vec<f64> {
        let mut f_red = vec![0.0_f64; self.n_indep];
        let n_dof = self.trow.len();
        for a in 0..n_dof {
            if self.trow[a].is_empty() {
                continue;
            }
            let fe = f_global[a] - kc[a];
            for &(ia, ca) in &self.trow[a] {
                f_red[ia] += ca * fe;
            }
        }
        f_red
    }

    /// Reconstruct `u = T·u_i + c`.
    fn reconstruct(&self, u_indep: &[f64], c: &[f64]) -> Vec<f64> {
        let n_dof = self.trow.len();
        let mut u = c.to_vec();
        for a in 0..n_dof {
            for &(ia, ca) in &self.trow[a] {
                u[a] += ca * u_indep[ia];
            }
        }
        u
    }
}

/// 6×6 master→slave constraint for a lever arm `r` (slave − master): the slave
/// DOF are `u_s = C·u_m`, with `t_s = t_m + θ_m × r` and `θ_s = θ_m`.
fn rigid_constraint(r: [f64; 3]) -> [[f64; 6]; 6] {
    let [rx, ry, rz] = r;
    [
        [1.0, 0.0, 0.0, 0.0, rz, -ry],
        [0.0, 1.0, 0.0, -rz, 0.0, rx],
        [0.0, 0.0, 1.0, ry, -rx, 0.0],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    ]
}

/// The internal system uses the model's [`DofMap`] numbering (the identity
/// `6·node + dof` unless the model has translations-only nodes); the returned
/// result is always expanded to the full `6·node + dof` layout.
pub struct FrameSolver3D {
    k_global: SparseMatrix,
    f_global: Vec<f64>,
    fixed_dofs: Vec<bool>,
    prescribed_values: Vec<Option<f64>>,
    k_original: SparseMatrix,
    n_dof: usize,
    /// DOF registry the system was assembled with.
    dof_map: DofMap,
    model: FrameModel3D,
    solver_selection: SolverSelection,
    member_equiv_loads: Vec<[f64; 12]>,
    /// Master–slave transformation for rigid links, or `None` if the model
    /// has no rigid links (fast path: existing free/constrained partition).
    master_slave: Option<MasterSlaveTransform>,
    /// Per-node 3×3 rotation matrices for inclined supports, or `None` for
    /// nodes without rotation.  Applied as block-diag(R, R) on the 6 DOFs.
    node_rotations: Vec<Option<[[f64; 3]; 3]>>,
}

impl FrameSolver3D {
    /// Create a solver from a [`FrameModel3D`].
    ///
    /// Clones the model, assembles the global stiffness matrix, and applies
    /// boundary conditions.
    ///
    /// The global system is assembled in the **system layout** of the model's
    /// [`DofMap`](crate::DofMap): exactly `6·node + dof` for every model
    /// without translations-only nodes, and the deterministic compaction
    /// otherwise.  The returned [`FrameAnalysisResult3D`] is always expanded
    /// back to the full `6·node + dof` layout, so the two layouts coincide
    /// bit-for-bit for all pre-solid models.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if the model has no nodes, if any member
    /// references an out-of-bounds node or has zero length / invalid
    /// orientation, if a 6-DOF element references a translations-only node
    /// (DOF conflict), or if a free DOF has no stiffness at all (nothing
    /// couples to it, so its row is empty); [`FemError::InvalidInput`] for
    /// non-finite model data.
    ///
    /// A *near*-null mode — a mechanism, where the DOFs are coupled but the
    /// constrained system is rank deficient (a free-ended member, a doubly
    /// released member, a solid node whose rotations nothing holds) — is not a
    /// property of the element list and is therefore detected from the
    /// factorisation's pivots by
    /// [`singularity::reject_if_mechanism`](crate::singularity), at
    /// [`solve`](FrameSolver3D::solve) / [`prepare`](Self::prepare) time.
    pub fn from_model(model: &FrameModel3D) -> Result<Self, FemError> {
        // --- DOF registry ---------------------------------------------------
        // The map is the identity `6·node + dof` unless the model has at
        // least one translations-only (solid) node, in which case the
        // compaction pass is active.
        let dof_map = model.dof_map();
        let n_dof = dof_map.n_global();
        if n_dof == 0 {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }

        // Solver-boundary re-validation: node coordinates
        for (idx, n) in model.nodes.iter().enumerate() {
            if !n.x.is_finite() || !n.y.is_finite() || !n.z.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "node {idx} has non-finite coordinates ({}, {}, {})",
                    n.x, n.y, n.z
                )));
            }
        }

        // Solver-boundary re-validation: nodal loads
        for &(node_idx, dof, value) in &model.nodal_forces {
            if node_idx >= model.nodes.len() {
                return Err(FemError::InvalidNode(format!(
                    "nodal load references node {node_idx} out of bounds (max {})",
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "nodal load at node {node_idx}, dof {dof} is non-finite: {value}"
                )));
            }
        }

        // Solver-boundary re-validation: fixed DOFs
        for &(node_idx, dof, value) in &model.fixed_dofs {
            if node_idx >= model.nodes.len() {
                return Err(FemError::InvalidNode(format!(
                    "fixed dof references node {node_idx} out of bounds (max {})",
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "fixed dof at node {node_idx}, dof {dof} is non-finite: {value}"
                )));
            }
        }

        // Validate members (including solver-boundary section re-validation)
        for (idx, m) in model.members.iter().enumerate() {
            if m.node_i >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "member {idx}: node_i {} out of bounds (max {})",
                    m.node_i,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if m.node_j >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "member {idx}: node_j {} out of bounds (max {})",
                    m.node_j,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            m.section.validate()?;
            let pi = model.nodes[m.node_i].coords();
            let pj = model.nodes[m.node_j].coords();
            m.local_axes(pi, pj)?;
        }

        // Validate shells (solver-boundary re-validation, since the model's
        // fields are only guarded by the `add_*` methods).
        for (idx, s) in model.shells.iter().enumerate() {
            for &n in &s.nodes {
                if n >= model.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "shell {idx}: node {n} out of bounds (max {})",
                        model.nodes.len().saturating_sub(1)
                    )));
                }
            }
            if !s.thickness.is_finite() || s.thickness <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "shell {idx}: thickness must be finite and positive, got {}",
                    s.thickness
                )));
            }
            if !s.shear_correction.is_finite() || s.shear_correction <= 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "shell {idx}: shear correction factor must be finite and \
                     positive, got {}",
                    s.shear_correction
                )));
            }
            shell::validate_geometry(&model.shell_coords(&s.nodes))?;
        }

        // Validate solids (solver-boundary re-validation of the same geometry
        // gates `add_solid_*` applies).
        for (idx, s) in model.solids.iter().enumerate() {
            for &n in s.nodes() {
                if n >= model.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "solid {idx}: node {n} out of bounds (max {})",
                        model.nodes.len().saturating_sub(1)
                    )));
                }
            }
            solid::validate_element_geometry(s, &model.solid_coords(s))?;
        }

        // DOF-conflict defense: every 6-DOF element must scatter into nodes
        // that actually carry the rotational DOFs.  The `add_*` methods
        // already refuse a member/shell on a solid-claimed node; this is the
        // solver-boundary belt-and-braces pass, so no future path can silently
        // lose an element's rotational coupling.
        //
        // Singularity (a rank-deficient `K_ff`, e.g. a solid node whose
        // rotations nothing holds) is **not** decided here: it is detected from
        // the pivots of the actual factorisation, in
        // [`singularity::reject_if_mechanism`](crate::singularity).
        model.validate_element_dofs(&dof_map)?;

        // Assemble global stiffness
        let mut k_global = SparseMatrix::new(n_dof);
        for m in &model.members {
            let pi = model.nodes[m.node_i].coords();
            let pj = model.nodes[m.node_j].coords();
            let k_e = m.global_stiffness(pi, pj)?;
            let dof_idx = [
                dof_map.index(m.node_i, 0),
                dof_map.index(m.node_i, 1),
                dof_map.index(m.node_i, 2),
                dof_map.index(m.node_i, 3),
                dof_map.index(m.node_i, 4),
                dof_map.index(m.node_i, 5),
                dof_map.index(m.node_j, 0),
                dof_map.index(m.node_j, 1),
                dof_map.index(m.node_j, 2),
                dof_map.index(m.node_j, 3),
                dof_map.index(m.node_j, 4),
                dof_map.index(m.node_j, 5),
            ];
            for a in 0..12 {
                for b in 0..12 {
                    if k_e[a][b] != 0.0 {
                        k_global.add(dof_idx[a], dof_idx[b], k_e[a][b]);
                    }
                }
            }
        }
        // Assemble flat shell elements.  The element's 24 global DOF are
        // `6*local_node + d`, identical to the frame's `6·node + d`, so the
        // scatter below is a pure index gather — no rotation is applied here
        // (the element stiffness is already global).
        for s in &model.shells {
            let coords = model.shell_coords(&s.nodes);
            let k_e = shell::element_global_stiffness(s, &coords)?;
            let mut dof_idx = [0usize; 24];
            for (i, &n) in s.nodes.iter().enumerate() {
                for d in 0..6 {
                    dof_idx[6 * i + d] = dof_map.index(n, d);
                }
            }
            for a in 0..24 {
                for b in 0..24 {
                    let v = k_e[a * 24 + b];
                    if v != 0.0 {
                        k_global.add(dof_idx[a], dof_idx[b], v);
                    }
                }
            }
        }
        // Assemble elastic links (two-node springs).
        for s in &model.springs {
            let (xi, yi, zi) = model.nodes[s.node_i].coords();
            let (xj, yj, zj) = model.nodes[s.node_j].coords();
            let k_e = spring_global_stiffness([xi, yi, zi], [xj, yj, zj], &s.stiffness, s.ref_vec)?;
            let dof_idx = [
                dof_map.index(s.node_i, 0),
                dof_map.index(s.node_i, 1),
                dof_map.index(s.node_i, 2),
                dof_map.index(s.node_i, 3),
                dof_map.index(s.node_i, 4),
                dof_map.index(s.node_i, 5),
                dof_map.index(s.node_j, 0),
                dof_map.index(s.node_j, 1),
                dof_map.index(s.node_j, 2),
                dof_map.index(s.node_j, 3),
                dof_map.index(s.node_j, 4),
                dof_map.index(s.node_j, 5),
            ];
            for a in 0..12 {
                for b in 0..12 {
                    if k_e[a][b] != 0.0 {
                        k_global.add(dof_idx[a], dof_idx[b], k_e[a][b]);
                    }
                }
            }
        }
        // Assemble grounded springs onto the global diagonal.
        for &(node, dof, ks) in &model.ground_springs {
            let idx = dof_map.index(node, dof);
            k_global.add(idx, idx, ks);
        }
        // Assemble solid elements.  The element's `3·n_nodes` global DOF are
        // `3*local_node + d` with `d` in `[ux, uy, uz]` — the solid
        // formulation is already global, so the scatter is a pure index gather
        // through the DofMap.
        for elem in &model.solids {
            let coords = model.solid_coords(elem);
            let (k_e, dim) = solid::element_global_stiffness(elem, &coords)?;
            let dof_idx = model.solid_dof_indices(elem, &dof_map);
            for a in 0..dim {
                for b in 0..dim {
                    let v = k_e[a * dim + b];
                    if v != 0.0 {
                        k_global.add(dof_idx[a], dof_idx[b], v);
                    }
                }
            }
        }
        k_global.compress();

        // ── Inclined supports: rotate K_global so local-DOF constraints become
        // global-axis constraints (P44).  The 3×3 rotation R is about the Z
        // axis; the 6-DOF transform is Q = block-diag(R, R).  K_rot = Q·K·Qᵀ.
        let mut node_rotations: Vec<Option<[[f64; 3]; 3]>> = vec![None; model.nodes.len()];
        let mut inclined_fixed: Vec<(usize, usize, Option<f64>)> = Vec::new();

        if !model.inclined_supports.is_empty() {
            k_global.compress();
            let mut k_dense = vec![vec![0.0_f64; n_dof]; n_dof];
            {
                let row_ptr = k_global.row_ptr();
                let csr_cols = k_global.csr_cols();
                let csr_vals = k_global.csr_vals();
                for r in 0..n_dof {
                    for idx in row_ptr[r]..row_ptr[r + 1] {
                        k_dense[r][csr_cols[idx]] = csr_vals[idx];
                    }
                }
            }

            for sup in &model.inclined_supports {
                let ni = sup.node_idx;
                if ni >= model.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "inclined support node {ni} out of bounds"
                    )));
                }
                let theta = sup.angle_deg.to_radians();
                let (c, s) = (theta.cos(), theta.sin());
                let r_mat = [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]];
                node_rotations[ni] = Some(r_mat);

                let d0 = dof_map.index(ni, 0);
                let d1 = dof_map.index(ni, 1);
                let d2 = dof_map.index(ni, 2);
                let d3 = dof_map.index(ni, 3);
                let d4 = dof_map.index(ni, 4);
                let d5 = dof_map.index(ni, 5);
                let idxs = [d0, d1, d2, d3, d4, d5];

                // K_rot = Q · K · Qᵀ  where Q = block-diag(R, R).
                // Apply in two passes: first K' = Q · K (rows), then K_rot = K' · Qᵀ (cols).
                // Row pass: for each 3-block (trans, rot) of the node's rows.
                for block_start in [0usize, 3] {
                    let p = [idxs[block_start], idxs[block_start + 1], idxs[block_start + 2]];
                    for col in 0..n_dof {
                        let k0 = k_dense[p[0]][col];
                        let k1 = k_dense[p[1]][col];
                        let k2 = k_dense[p[2]][col];
                        k_dense[p[0]][col] = r_mat[0][0] * k0 + r_mat[0][1] * k1 + r_mat[0][2] * k2;
                        k_dense[p[1]][col] = r_mat[1][0] * k0 + r_mat[1][1] * k1 + r_mat[1][2] * k2;
                        k_dense[p[2]][col] = r_mat[2][0] * k0 + r_mat[2][1] * k1 + r_mat[2][2] * k2;
                    }
                }
                // Column pass: for each 3-block of the node's columns.
                for block_start in [0usize, 3] {
                    let p = [idxs[block_start], idxs[block_start + 1], idxs[block_start + 2]];
                    for row in 0..n_dof {
                        let k0 = k_dense[row][p[0]];
                        let k1 = k_dense[row][p[1]];
                        let k2 = k_dense[row][p[2]];
                        k_dense[row][p[0]] = k0 * r_mat[0][0] + k1 * r_mat[1][0] + k2 * r_mat[2][0];
                        k_dense[row][p[1]] = k0 * r_mat[0][1] + k1 * r_mat[1][1] + k2 * r_mat[2][1];
                        k_dense[row][p[2]] = k0 * r_mat[0][2] + k1 * r_mat[1][2] + k2 * r_mat[2][2];
                    }
                }

                for (dof, &constrained) in sup.constrained.iter().enumerate() {
                    if constrained {
                        inclined_fixed.push((ni, dof, sup.prescribed[dof]));
                    }
                }
            }

            k_global = SparseMatrix::new(n_dof);
            for r in 0..n_dof {
                for col in 0..n_dof {
                    if k_dense[r][col].abs() > 0.0 {
                        k_global.add(r, col, k_dense[r][col]);
                    }
                }
            }
            k_global.compress();
        }

        // Singularity guard (algebraic): a free DOF whose row of the
        // unconstrained matrix is empty has no stiffness at all — nothing
        // couples to it — so the system would be singular.  Report it by name
        // instead of letting the factorisation fail cryptically.
        let fixed_dofs = {
            let mut fixed = vec![false; n_dof];
            for &(node_idx, dof, _value) in &model.fixed_dofs {
                let idx = dof_map.index(node_idx, dof);
                fixed[idx] = true;
            }
            for &(node_idx, dof, _value) in &inclined_fixed {
                let idx = dof_map.index(node_idx, dof);
                fixed[idx] = true;
            }
            fixed
        };
        {
            // Build slave-DOF mask: slave DOFs are condensed out by the
            // master–slave transformation and do not need their own stiffness.
            let mut is_slave = vec![false; n_dof];
            for link in &model.rigid_links {
                for d in 0..6 {
                    if dof_map.has_dof(link.slave, d) {
                        is_slave[dof_map.index(link.slave, d)] = true;
                    }
                }
            }
            let row_ptr = k_global.row_ptr();
            for i in 0..n_dof {
                if fixed_dofs[i] || is_slave[i] || row_ptr[i] != row_ptr[i + 1] {
                    continue;
                }
                let (node, dof) = dof_map.owner(i);
                return Err(FemError::InvalidModel(format!(
                    "DOF {} ({}) at node {node} has no stiffness: no element couples to it, \
                     so the system is singular — add an element that uses this node, or \
                     restrain the DOF",
                    crate::singularity::dof_label(dof),
                    Dof3D::ALL[dof].name()
                )));
            }
        }

        // Assemble global load vector from the model's own loads.  The single
        // implementation lives in `assemble_load_vector`, shared with the
        // prepared (pre-factored) path.
        let (mut f_global, member_equiv_loads) = model.assemble_load_vector(
            &model.nodal_forces,
            &model.member_loads,
            &model.shell_loads,
            &model.shell_body_loads,
            &model.solid_loads,
            &dof_map,
        )?;

        // Rotate f_global for inclined supports: f_rot = Q · f.
        for (ni, rot) in node_rotations.iter().enumerate() {
            if let Some(r_mat) = rot {
                let d0 = dof_map.index(ni, 0);
                let d1 = dof_map.index(ni, 1);
                let d2 = dof_map.index(ni, 2);
                let d3 = dof_map.index(ni, 3);
                let d4 = dof_map.index(ni, 4);
                let d5 = dof_map.index(ni, 5);
                for block_start in [0usize, 3] {
                    let p = [d0, d1, d2, d3, d4, d5];
                    let f0 = f_global[p[block_start]];
                    let f1 = f_global[p[block_start + 1]];
                    let f2 = f_global[p[block_start + 2]];
                    f_global[p[block_start]] =
                        r_mat[0][0] * f0 + r_mat[0][1] * f1 + r_mat[0][2] * f2;
                    f_global[p[block_start + 1]] =
                        r_mat[1][0] * f0 + r_mat[1][1] * f1 + r_mat[1][2] * f2;
                    f_global[p[block_start + 2]] =
                        r_mat[2][0] * f0 + r_mat[2][1] * f1 + r_mat[2][2] * f2;
                }
            }
        }

        // Apply boundary conditions
        let mut prescribed_values = vec![None; n_dof];
        for &(node_idx, dof, value) in &model.fixed_dofs {
            let idx = dof_map.index(node_idx, dof);
            prescribed_values[idx] = Some(value);
        }
        for &(node_idx, dof, value) in &inclined_fixed {
            let idx = dof_map.index(node_idx, dof);
            prescribed_values[idx] = Some(value.unwrap_or(0.0));
        }

        let k_original = k_global.clone();

        // Build master–slave transformation for rigid links (if any).
        let master_slave = MasterSlaveTransform::build(
            &model.rigid_links,
            &dof_map,
            &fixed_dofs,
            n_dof,
        );

        Ok(Self {
            k_global,
            f_global,
            fixed_dofs,
            prescribed_values,
            k_original,
            n_dof,
            dof_map,
            model: model.clone(),
            solver_selection: SolverSelection::Auto,
            member_equiv_loads,
            master_slave,
            node_rotations,
        })
    }

    /// Configure the solver backend.
    pub fn set_solver(&mut self, selection: SolverSelection) {
        self.solver_selection = selection;
    }

    /// Back-transform `u_global`, `f_global`, and `k_original` from the rotated
    /// inclined-support frame to global coordinates (P44).
    ///
    /// After solving in the rotated system, the displacement, load, and
    /// stiffness must be rotated back so that `R = K·u − f` yields reactions
    /// in global coordinates.  `u = Qᵀ·u_rot`, `f = Qᵀ·f_rot`,
    /// `K = Qᵀ·K_rot·Q` where `Q = block-diag(R, R)`.
    fn transform_back_to_global(
        &self,
        u_global: &mut [f64],
        f_global: &mut [f64],
        k_original: &mut SparseMatrix,
    ) {
        transform_back_to_global_impl(
            &self.node_rotations,
            &self.dof_map,
            self.n_dof,
            u_global,
            f_global,
            k_original,
        );
    }

    /// Solve the 3D frame and return an owned analysis result.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if all DOFs are constrained, or if the
    /// constrained system has a near-null mode (a structural mechanism) —
    /// detected from the factorisation's pivots and reported with the DOFs
    /// that carry the mode, see
    /// [`singularity`](crate::singularity).
    /// [`FemError::SolverError`] if the linear solve fails for any other
    /// reason.
    pub fn solve(&self) -> Result<FrameAnalysisResult3D, FemError> {
        let n_dof = self.n_dof;

        // Assemble global load vector (already stored)
        let f_global = self.f_global.clone();

        // ── Master–slave path (rigid links) ──────────────────────────────
        if let Some(ms) = &self.master_slave {
            let mut k_csr = self.k_global.clone();
            k_csr.compress();
            let row_ptr = k_csr.row_ptr().to_vec();
            let csr_cols = k_csr.csr_cols().to_vec();
            let csr_vals = k_csr.csr_vals().to_vec();

            let c = ms.known_vector(&self.fixed_dofs, &self.prescribed_values, n_dof);

            let k_red = ms.reduced_stiffness(&row_ptr, &csr_cols, &csr_vals);
            let kc = k_csr.matvec(&c);
            let f_red = ms.reduced_load(&f_global, &kc);

            let n_indep = ms.n_indep;
            let mut u_global = if n_indep == 0 {
                c
            } else {
                // Build indep→global mapping for singularity detection.
                let mut indep_to_global = vec![usize::MAX; n_indep];
                for g in 0..n_dof {
                    if ms.is_slave[g] || self.fixed_dofs[g] {
                        continue;
                    }
                    if let Some(&(ia, _)) = ms.trow[g].first() {
                        indep_to_global[ia] = g;
                    }
                }

                let registry = SolverRegistry::default();
                let mut solver = registry
                    .create_selected(&k_red, &self.solver_selection)
                    .map_err(FemError::from)?;

                let factor_result = solver.factor(&k_red);
                if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                    &k_red,
                    solver.as_ref(),
                    &self.dof_map,
                    &indep_to_global,
                ) {
                    return Err(mechanism);
                }
                factor_result?;
                let u_indep = solver.solve(&f_red)?;

                for &v in &u_indep {
                    if !v.is_finite() {
                        return Err(FemError::SolverError {
                            source: section_properties::fea::solver::SolverError::SingularMatrix(
                                "solution contains non-finite values".to_string(),
                            ),
                            message: "linear solve produced NaN or infinity".to_string(),
                        });
                    }
                }

                ms.reconstruct(&u_indep, &c)
            };

            let mut k_orig = self.k_original.clone();
            let mut f_glob = f_global.clone();
            self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_orig);
            return recover_frame_result_3d(
                &self.model,
                &self.dof_map,
                &self.fixed_dofs,
                &k_orig,
                u_global,
                &f_glob,
                &self.member_equiv_loads,
            );
        }

        // ── Standard free/constrained partition (no rigid links) ─────────
        // Partition free / constrained DOFs
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for (i, &fixed) in self.fixed_dofs.iter().enumerate().take(n_dof) {
            if !fixed {
                global_to_free[i] = Some(free_to_global.len());
                free_to_global.push(i);
            }
        }
        let n_free = free_to_global.len();

        // Build full displacement vector
        let mut u_global = vec![0.0; n_dof];

        if n_free == 0 {
            // All constrained — just use prescribed values
            for (i, u_slot) in u_global.iter_mut().enumerate().take(n_dof) {
                if self.fixed_dofs[i] {
                    *u_slot = self.prescribed_values[i].unwrap_or(0.0);
                }
            }
        } else {
            // Build reduced system: K_ff * u_f = F_f - K_fc * u_c
            let mut k_orig_csr = self.k_global.clone();
            k_orig_csr.compress();
            let row_ptr = k_orig_csr.row_ptr();
            let csr_cols = k_orig_csr.csr_cols();
            let csr_vals = k_orig_csr.csr_vals();

            let mut k_ff = SparseMatrix::new(n_free);
            let mut f_reduced = vec![0.0; n_free];

            for (free_idx, &global_i) in free_to_global.iter().enumerate() {
                f_reduced[free_idx] = f_global[global_i];
                for idx in row_ptr[global_i]..row_ptr[global_i + 1] {
                    let global_j = csr_cols[idx];
                    let val = csr_vals[idx];
                    if let Some(free_j) = global_to_free[global_j] {
                        k_ff.add(free_idx, free_j, val);
                    } else {
                        let u_c = self.prescribed_values[global_j].unwrap_or(0.0);
                        f_reduced[free_idx] -= val * u_c;
                    }
                }
            }
            k_ff.compress();

            // Solve
            let registry = SolverRegistry::default();
            let mut solver = registry
                .create_selected(&k_ff, &self.solver_selection)
                .map_err(FemError::from)?;
            let solver_name = solver.name().to_string();

            // Detect a (near-)null mode of the **constrained** system from the
            // pivots of the factorization we are about to use.  On the healthy
            // path this is a scan of already-computed pivots; the named mode
            // shape is only recovered when the system is rejected.  A
            // near-singular `K_ff` must never be back-substituted: the answer
            // would be round-off amplified without bound.
            let factor_result = solver.factor(&k_ff);
            if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                &k_ff,
                solver.as_ref(),
                &self.dof_map,
                &free_to_global,
            ) {
                return Err(mechanism);
            }
            factor_result?;
            let u_free = solver.solve(&f_reduced)?;

            // Check for non-finite solution
            for &v in &u_free {
                if !v.is_finite() {
                    return Err(FemError::SolverError {
                        source: section_properties::fea::solver::SolverError::SingularMatrix(
                            "solution contains non-finite values".to_string(),
                        ),
                        message: "linear solve produced NaN or infinity".to_string(),
                    });
                }
            }

            // Reconstruct full displacement vector
            for (free_idx, &global_idx) in free_to_global.iter().enumerate() {
                u_global[global_idx] = u_free[free_idx];
            }
            for (i, u_slot) in u_global.iter_mut().enumerate().take(n_dof) {
                if self.fixed_dofs[i] {
                    *u_slot = self.prescribed_values[i].unwrap_or(0.0);
                }
            }

            let _ = solver_name; // used in result below
        }

        // Recover reactions and internal forces from the displacement field.
        let mut k_orig = self.k_original.clone();
        let mut f_glob = f_global.clone();
        self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_orig);
        recover_frame_result_3d(
            &self.model,
            &self.dof_map,
            &self.fixed_dofs,
            &k_orig,
            u_global,
            &f_glob,
            &self.member_equiv_loads,
        )
    }

    /// Solve with an additional geometric stiffness matrix `K_g` added to the
    /// elastic stiffness: `(K + K_g)·u = f`.
    ///
    /// Used by P-Delta analysis. The load vector, boundary conditions, and
    /// post-processing are identical to [`solve`]; only the stiffness matrix
    /// is modified. Reactions are recovered with `K + K_g` so that equilibrium
    /// `R = (K + K_g)·u − f` holds exactly.
    ///
    /// [`solve`]: Self::solve
    pub(crate) fn solve_with_geometric_stiffness(
        &self,
        kg: &SparseMatrix,
    ) -> Result<FrameAnalysisResult3D, FemError> {
        let n_dof = self.n_dof;

        let f_global = self.f_global.clone();

        // Build K + K_g (used for both solving and reaction recovery).
        let mut k_total = self.k_global.clone();
        for g in 0..n_dof {
            for idx in kg.row_ptr()[g]..kg.row_ptr()[g + 1] {
                let col = kg.csr_cols()[idx];
                k_total.add(g, col, kg.csr_vals()[idx]);
            }
        }
        k_total.compress();

        // ── Master–slave path (rigid links) ──────────────────────────────
        if let Some(ms) = &self.master_slave {
            let row_ptr = k_total.row_ptr().to_vec();
            let csr_cols = k_total.csr_cols().to_vec();
            let csr_vals = k_total.csr_vals().to_vec();

            let c = ms.known_vector(&self.fixed_dofs, &self.prescribed_values, n_dof);

            let k_red = ms.reduced_stiffness(&row_ptr, &csr_cols, &csr_vals);
            let kc = k_total.matvec(&c);
            let f_red = ms.reduced_load(&f_global, &kc);

            let n_indep = ms.n_indep;
            let mut u_global = if n_indep == 0 {
                c
            } else {
                let mut indep_to_global = vec![usize::MAX; n_indep];
                for g in 0..n_dof {
                    if ms.is_slave[g] || self.fixed_dofs[g] {
                        continue;
                    }
                    if let Some(&(ia, _)) = ms.trow[g].first() {
                        indep_to_global[ia] = g;
                    }
                }

                let registry = SolverRegistry::default();
                let mut solver = registry
                    .create_selected(&k_red, &self.solver_selection)
                    .map_err(FemError::from)?;
                let factor_result = solver.factor(&k_red);
                if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                    &k_red,
                    solver.as_ref(),
                    &self.dof_map,
                    &indep_to_global,
                ) {
                    return Err(mechanism);
                }
                factor_result?;
                let u_indep = solver.solve(&f_red)?;

                for &v in &u_indep {
                    if !v.is_finite() {
                        return Err(FemError::SolverError {
                            source: section_properties::fea::solver::SolverError::SingularMatrix(
                                "solution contains non-finite values".to_string(),
                            ),
                            message: "P-Delta solve produced NaN or infinity".to_string(),
                        });
                    }
                }

                ms.reconstruct(&u_indep, &c)
            };

            let mut f_glob = f_global.clone();
            let mut k_tot = k_total.clone();
            self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_tot);
            return recover_frame_result_3d(
                &self.model,
                &self.dof_map,
                &self.fixed_dofs,
                &k_tot,
                u_global,
                &f_glob,
                &self.member_equiv_loads,
            );
        }

        // ── Standard free/constrained partition (no rigid links) ─────────
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for (i, &fixed) in self.fixed_dofs.iter().enumerate().take(n_dof) {
            if !fixed {
                global_to_free[i] = Some(free_to_global.len());
                free_to_global.push(i);
            }
        }
        let n_free = free_to_global.len();

        let mut u_global = vec![0.0; n_dof];

        if n_free == 0 {
            for (i, u_slot) in u_global.iter_mut().enumerate().take(n_dof) {
                if self.fixed_dofs[i] {
                    *u_slot = self.prescribed_values[i].unwrap_or(0.0);
                }
            }
        } else {
            let row_ptr = k_total.row_ptr();
            let csr_cols = k_total.csr_cols();
            let csr_vals = k_total.csr_vals();

            let mut k_ff = SparseMatrix::new(n_free);
            let mut f_reduced = vec![0.0; n_free];

            for (free_idx, &global_i) in free_to_global.iter().enumerate() {
                f_reduced[free_idx] = f_global[global_i];
                for idx in row_ptr[global_i]..row_ptr[global_i + 1] {
                    let global_j = csr_cols[idx];
                    let val = csr_vals[idx];
                    if let Some(free_j) = global_to_free[global_j] {
                        k_ff.add(free_idx, free_j, val);
                    } else {
                        let u_c = self.prescribed_values[global_j].unwrap_or(0.0);
                        f_reduced[free_idx] -= val * u_c;
                    }
                }
            }
            k_ff.compress();

            let registry = SolverRegistry::default();
            let mut solver = registry
                .create_selected(&k_ff, &self.solver_selection)
                .map_err(FemError::from)?;
            let factor_result = solver.factor(&k_ff);
            if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                &k_ff,
                solver.as_ref(),
                &self.dof_map,
                &free_to_global,
            ) {
                return Err(mechanism);
            }
            factor_result?;
            let u_free = solver.solve(&f_reduced)?;

            for &v in &u_free {
                if !v.is_finite() {
                    return Err(FemError::SolverError {
                        source: section_properties::fea::solver::SolverError::SingularMatrix(
                            "solution contains non-finite values".to_string(),
                        ),
                        message: "P-Delta solve produced NaN or infinity".to_string(),
                    });
                }
            }

            for (free_idx, &global_idx) in free_to_global.iter().enumerate() {
                u_global[global_idx] = u_free[free_idx];
            }
            for (i, u_slot) in u_global.iter_mut().enumerate().take(n_dof) {
                if self.fixed_dofs[i] {
                    *u_slot = self.prescribed_values[i].unwrap_or(0.0);
                }
            }
        }

        let mut f_glob = f_global.clone();
        let mut k_tot = k_total.clone();
        self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_tot);
        recover_frame_result_3d(
            &self.model,
            &self.dof_map,
            &self.fixed_dofs,
            &k_tot,
            u_global,
            &f_glob,
            &self.member_equiv_loads,
        )
    }

    /// Borrow the underlying model.
    pub fn model(&self) -> &FrameModel3D {
        &self.model
    }
}

/// Recover reactions, member end forces, and spring forces from a solved
/// displacement field.
///
/// This is the **single** post-processing implementation.  It is shared by
/// [`FrameSolver3D::solve`] and
/// [`PreparedFrameAnalysis3D`](crate::frame3d::PreparedFrameAnalysis3D), so
/// both report identical formulas (and a prepared solve cannot drift from a
/// direct solve).
///
/// - Reactions: `R = K_original·u − f_global` (global, system layout).
/// - Member end forces: `f_local = K_local·u_local − f_eq_local`, with
///   `f_eq_local` the condensed equivalent load from `member_equiv_loads`
///   (zero for unloaded members) and released rotations masked to zero.
/// - Spring forces: local diagonal components, tension positive.
/// - Grounded-spring forces: `−k·u`.
///
/// `u_global` is in the **system layout** of `dof_map`; the returned result is
/// Back-transform solution vectors and stiffness from inclined-support local
/// coordinates to the global system: `u = Qᵀ·u_rot`, `f = Qᵀ·f_rot`,
/// `K = Qᵀ·K_rot·Q`.  Shared by `FrameSolver3D` and `PreparedFrameAnalysis3D`.
fn transform_back_to_global_impl(
    node_rotations: &[Option<[[f64; 3]; 3]>],
    dof_map: &DofMap,
    n_dof: usize,
    u_global: &mut [f64],
    f_global: &mut [f64],
    k_original: &mut SparseMatrix,
) {
    if node_rotations.iter().all(|r| r.is_none()) {
        return;
    }
    let n = n_dof;

    for (ni, rot) in node_rotations.iter().enumerate() {
        if let Some(r_mat) = rot {
            let d0 = dof_map.index(ni, 0);
            let d1 = dof_map.index(ni, 1);
            let d2 = dof_map.index(ni, 2);
            let d3 = dof_map.index(ni, 3);
            let d4 = dof_map.index(ni, 4);
            let d5 = dof_map.index(ni, 5);
            let idxs = [d0, d1, d2, d3, d4, d5];
            for block_start in [0usize, 3] {
                let p = [idxs[block_start], idxs[block_start + 1], idxs[block_start + 2]];
                let u0 = u_global[p[0]];
                let u1 = u_global[p[1]];
                let u2 = u_global[p[2]];
                u_global[p[0]] = r_mat[0][0] * u0 + r_mat[1][0] * u1 + r_mat[2][0] * u2;
                u_global[p[1]] = r_mat[0][1] * u0 + r_mat[1][1] * u1 + r_mat[2][1] * u2;
                u_global[p[2]] = r_mat[0][2] * u0 + r_mat[1][2] * u1 + r_mat[2][2] * u2;
                let f0 = f_global[p[0]];
                let f1 = f_global[p[1]];
                let f2 = f_global[p[2]];
                f_global[p[0]] = r_mat[0][0] * f0 + r_mat[1][0] * f1 + r_mat[2][0] * f2;
                f_global[p[1]] = r_mat[0][1] * f0 + r_mat[1][1] * f1 + r_mat[2][1] * f2;
                f_global[p[2]] = r_mat[0][2] * f0 + r_mat[1][2] * f1 + r_mat[2][2] * f2;
            }
        }
    }

    k_original.compress();
    let mut k_dense = vec![vec![0.0_f64; n]; n];
    {
        let row_ptr = k_original.row_ptr();
        let csr_cols = k_original.csr_cols();
        let csr_vals = k_original.csr_vals();
        for r in 0..n {
            for idx in row_ptr[r]..row_ptr[r + 1] {
                k_dense[r][csr_cols[idx]] = csr_vals[idx];
            }
        }
    }
    for (ni, rot) in node_rotations.iter().enumerate() {
        if let Some(r_mat) = rot {
            let d0 = dof_map.index(ni, 0);
            let d1 = dof_map.index(ni, 1);
            let d2 = dof_map.index(ni, 2);
            let d3 = dof_map.index(ni, 3);
            let d4 = dof_map.index(ni, 4);
            let d5 = dof_map.index(ni, 5);
            let idxs = [d0, d1, d2, d3, d4, d5];
            for block_start in [0usize, 3] {
                let p = [idxs[block_start], idxs[block_start + 1], idxs[block_start + 2]];
                for col in 0..n {
                    let k0 = k_dense[p[0]][col];
                    let k1 = k_dense[p[1]][col];
                    let k2 = k_dense[p[2]][col];
                    k_dense[p[0]][col] =
                        r_mat[0][0] * k0 + r_mat[1][0] * k1 + r_mat[2][0] * k2;
                    k_dense[p[1]][col] =
                        r_mat[0][1] * k0 + r_mat[1][1] * k1 + r_mat[2][1] * k2;
                    k_dense[p[2]][col] =
                        r_mat[0][2] * k0 + r_mat[1][2] * k1 + r_mat[2][2] * k2;
                }
            }
            for block_start in [0usize, 3] {
                let p = [idxs[block_start], idxs[block_start + 1], idxs[block_start + 2]];
                for row in 0..n {
                    let k0 = k_dense[row][p[0]];
                    let k1 = k_dense[row][p[1]];
                    let k2 = k_dense[row][p[2]];
                    k_dense[row][p[0]] =
                        k0 * r_mat[0][0] + k1 * r_mat[0][1] + k2 * r_mat[0][2];
                    k_dense[row][p[1]] =
                        k0 * r_mat[1][0] + k1 * r_mat[1][1] + k2 * r_mat[1][2];
                    k_dense[row][p[2]] =
                        k0 * r_mat[2][0] + k1 * r_mat[2][1] + k2 * r_mat[2][2];
                }
            }
        }
    }
    *k_original = SparseMatrix::new(n);
    for r in 0..n {
        for col in 0..n {
            if k_dense[r][col].abs() > 0.0 {
                k_original.add(r, col, k_dense[r][col]);
            }
        }
    }
    k_original.compress();
}

/// expanded to the full `6·node + dof` layout (rotational slots of
/// translations-only nodes are exactly zero).  For the identity map the
/// expansion is a straight copy, so pre-solid results are bit-identical.
fn recover_frame_result_3d(
    model: &FrameModel3D,
    dof_map: &DofMap,
    fixed_dofs: &[bool],
    k_original: &SparseMatrix,
    u_global: Vec<f64>,
    f_global: &[f64],
    member_equiv_loads: &[[f64; 12]],
) -> Result<FrameAnalysisResult3D, FemError> {
    let n_dof = u_global.len();

    // Recover reactions: R = K·u - f (system layout)
    let ku = k_original.matvec(&u_global);
    let reactions: Vec<f64> = (0..n_dof).map(|i| ku[i] - f_global[i]).collect();

    // Recover member end forces (local coordinates)
    let mut member_end_forces = Vec::with_capacity(model.members.len());
    for (member_idx, m) in model.members.iter().enumerate() {
        let pi = model.nodes[m.node_i].coords();
        let pj = model.nodes[m.node_j].coords();
        // End forces follow the **released** stiffness: the condensed
        // matrix has zero rows/columns at the released DOFs, so a hinge
        // end reports exactly zero moment (and the sibling-side forces
        // already carry the hinge's effect).
        let T = m.transformation_matrix(pi, pj)?;
        let C = m.offset_transformation_matrix();

        // Use flexible-end positions for K_local (same as global_stiffness).
        let (x_hat, y_hat, z_hat) = m.local_axes(pi, pj)?;
        let off_i = m.offsets.start;
        let off_j = m.offsets.end;
        let pi_flex = (
            pi.0 + x_hat[0] * off_i[0] + y_hat[0] * off_i[1] + z_hat[0] * off_i[2],
            pi.1 + x_hat[1] * off_i[0] + y_hat[1] * off_i[1] + z_hat[1] * off_i[2],
            pi.2 + x_hat[2] * off_i[0] + y_hat[2] * off_i[1] + z_hat[2] * off_i[2],
        );
        let pj_flex = (
            pj.0 + x_hat[0] * off_j[0] + y_hat[0] * off_j[1] + z_hat[0] * off_j[2],
            pj.1 + x_hat[1] * off_j[0] + y_hat[1] * off_j[1] + z_hat[1] * off_j[2],
            pj.2 + x_hat[2] * off_j[0] + y_hat[2] * off_j[1] + z_hat[2] * off_j[2],
        );
        let k_local = m.stiffness_with_releases(pi_flex, pj_flex)?;

        // Extract 12 global DOFs for this member (through the DofMap)
        let u_global_e: [f64; 12] = [
            u_global[dof_map.index(m.node_i, 0)],
            u_global[dof_map.index(m.node_i, 1)],
            u_global[dof_map.index(m.node_i, 2)],
            u_global[dof_map.index(m.node_i, 3)],
            u_global[dof_map.index(m.node_i, 4)],
            u_global[dof_map.index(m.node_i, 5)],
            u_global[dof_map.index(m.node_j, 0)],
            u_global[dof_map.index(m.node_j, 1)],
            u_global[dof_map.index(m.node_j, 2)],
            u_global[dof_map.index(m.node_j, 3)],
            u_global[dof_map.index(m.node_j, 4)],
            u_global[dof_map.index(m.node_j, 5)],
        ];

        // Transform to local node: u_local_node = T · u_global
        let mut u_local_node = [0.0f64; 12];
        for i in 0..12 {
            for j in 0..12 {
                u_local_node[i] += T[i][j] * u_global_e[j];
            }
        }

        // Apply rigid end offsets: u_local_flex = C · u_local_node
        let mut u_local_flex = [0.0f64; 12];
        for i in 0..12 {
            for j in 0..12 {
                u_local_flex[i] += C[i][j] * u_local_node[j];
            }
        }

        // Local end forces at flexible ends:
        // f_local = K_local · u_local_flex − f_eq_local
        // The equivalent load correction accounts for distributed member
        // loads. Without member loads f_eq_local = 0 and this reduces to
        // the Phase 134 formula.  A released rotation transmits no
        // moment, so its end force is zeroed (mask).
        let mut f_local = [0.0f64; 12];
        for i in 0..12 {
            for j in 0..12 {
                f_local[i] += k_local[i][j] * u_local_flex[j];
            }
            f_local[i] -= member_equiv_loads[member_idx][i];
        }
        f_local = m.mask_released_end_forces(f_local);

        member_end_forces.push(f_local);
    }

    // Constrained DOFs as (node_idx, dof), in system-index (== map) order so
    // the list is identical to the pre-compaction ordering whenever the map
    // is the identity.
    let constrained_dofs: Vec<(usize, usize)> = {
        let mut out = Vec::new();
        for node in 0..model.n_nodes() {
            for dof in 0..dof_map.node_dof_count(node) {
                if fixed_dofs[dof_map.index(node, dof)] {
                    out.push((node, dof));
                }
            }
        }
        out
    };

    let node_coords: Vec<(f64, f64, f64)> = model.nodes.iter().map(|n| n.coords()).collect();
    let member_nodes: Vec<(usize, usize)> =
        model.members.iter().map(|m| (m.node_i, m.node_j)).collect();
    let member_ref_vecs: Vec<[f64; 3]> = model.members.iter().map(|m| m.ref_vec).collect();

    // Recover spring forces: local diagonal components (tension positive).
    let mut spring_forces = Vec::with_capacity(model.springs.len());
    for s in &model.springs {
        let (xi, yi, zi) = model.nodes[s.node_i].coords();
        let (xj, yj, zj) = model.nodes[s.node_j].coords();
        let mut ui = [0.0_f64; 6];
        let mut uj = [0.0_f64; 6];
        for d in 0..6 {
            ui[d] = u_global[dof_map.index(s.node_i, d)];
            uj[d] = u_global[dof_map.index(s.node_j, d)];
        }
        spring_forces.push(spring_local_force(
            [xi, yi, zi],
            [xj, yj, zj],
            &s.stiffness,
            s.ref_vec,
            ui,
            uj,
        )?);
    }
    let ground_spring_forces: Vec<f64> = model
        .ground_springs
        .iter()
        .map(|&(node, dof, ks)| -ks * u_global[dof_map.index(node, dof)])
        .collect();

    // Expand the system-layout vectors into the full `6·node + dof` result
    // layout (absent rotational slots read exactly 0.0).
    let displacements = dof_map.expand(&u_global);
    let reactions = dof_map.expand(&reactions);

    Ok(FrameAnalysisResult3D {
        displacements,
        reactions,
        member_end_forces,
        spring_forces,
        ground_spring_forces,
        node_coords,
        member_nodes,
        member_ref_vecs,
        constrained_dofs,
        n_nodes: model.nodes.len(),
        n_members: model.members.len(),
    })
}

// ---------------------------------------------------------------------------
// Prepared 3-D analysis — assemble / condense / factor once, then per-case RHS
// ---------------------------------------------------------------------------

impl FrameModel3D {
    /// Prepare a 3-D analysis with the stiffness matrix factored **once**.
    ///
    /// The global stiffness is assembled, boundary conditions are condensed,
    /// and `K_ff` is factorised during this call.  Afterwards any number of
    /// load cases and combinations can be solved with one back-substitution
    /// each — no re-assembly of `K`, no re-condensation, no re-factorisation.
    ///
    /// This mirrors the 2-D [`PreparedFrameAnalysis`](crate::frame::PreparedFrameAnalysis).
    ///
    /// ```no_run
    /// # use structural_analysis::{FrameModel3D, FrameSection3D};
    /// # use structural_analysis::loadcase3d::FrameLoadCase3D;
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// # let mut model = FrameModel3D::new();
    /// # let a = model.add_node(0.0, 0.0, 0.0)?;
    /// # let b = model.add_node(0.0, 0.0, 3.0)?;
    /// # model.add_member(a, b, FrameSection3D::new(
    /// #     200e9, 80e9, 1e-3, 1e-6, 2e-6, 3e-6)?, [0.0, 0.0, 1.0])?;
    /// # model.fix_node(a)?;
    /// let mut dead = FrameLoadCase3D::new("dead");
    /// dead.add_nodal_load(b, 2, -1000.0)?;
    /// let prepared = model.prepare()?;
    /// let results = prepared.solve_cases(&[dead])?;
    /// assert_eq!(results.len(), 1);
    /// # Ok(())
    /// # }
    /// ```
    ///
    /// # Errors
    ///
    /// Same as [`FrameSolver3D::from_model`], plus
    /// [`FemError::InvalidModel`] if the constrained system has a structural
    /// mechanism (see [`crate::singularity`]) and [`FemError::SolverError`] if
    /// factorising `K_ff` fails.
    pub fn prepare(&self) -> Result<PreparedFrameAnalysis3D<'_>, FemError> {
        self.prepare_with(SolverSelection::Auto)
    }

    /// Prepare with an explicit solver backend selection.
    ///
    /// Like [`Self::prepare`] but uses `selection` instead of
    /// [`SolverSelection::Auto`].  The selection is authoritative: an unknown
    /// or incapable backend is an error, never a silent fallback.
    ///
    /// # Errors
    ///
    /// Same as [`Self::prepare`].
    pub fn prepare_with(
        &self,
        selection: SolverSelection,
    ) -> Result<PreparedFrameAnalysis3D<'_>, FemError> {
        self.prepare_impl(selection, None)
    }

    /// Prepare with a caller-supplied linear solver.
    ///
    /// The solver is handed to the prepared analysis unfactored; `prepare`
    /// calls [`LinearSolver::factor`] on it exactly once.  This exists so
    /// tests can observe the factor/solve counts (and so embedders can plug
    /// in an external backend).
    ///
    /// # Errors
    ///
    /// Same as [`Self::prepare`].
    #[doc(hidden)]
    pub fn prepare_with_solver(
        &self,
        solver: Box<dyn LinearSolver>,
    ) -> Result<PreparedFrameAnalysis3D<'_>, FemError> {
        self.prepare_impl(SolverSelection::Auto, Some(solver))
    }

    fn prepare_impl(
        &self,
        selection: SolverSelection,
        injected: Option<Box<dyn LinearSolver>>,
    ) -> Result<PreparedFrameAnalysis3D<'_>, FemError> {
        // Reuse the validated assembly path so the prepared stiffness matrix is
        // bit-identical to the one `solve()` would build.
        let frame = FrameSolver3D::from_model(self)?;
        let n_dof = frame.n_dof;

        // ── Master–slave path (rigid links) ──────────────────────────────
        if let Some(ms) = &frame.master_slave {
            let mut k_csr = frame.k_global.clone();
            k_csr.compress();
            let (row_ptr, csr_cols, csr_vals) = k_csr.csr_data();

            let k_red = ms.reduced_stiffness(row_ptr, csr_cols, csr_vals);
            let n_indep = ms.n_indep;

            // Build indep→global mapping for singularity detection.
            let mut indep_to_global = vec![usize::MAX; n_indep];
            for g in 0..n_dof {
                if ms.is_slave[g] || frame.fixed_dofs[g] {
                    continue;
                }
                if let Some(&(ia, _)) = ms.trow[g].first() {
                    indep_to_global[ia] = g;
                }
            }

            let (factored, solver_name) = if n_indep == 0 {
                (None, None)
            } else {
                let (mut solver, name) = match injected {
                    Some(solver) => {
                        let name = solver.name().to_string();
                        (solver, name)
                    }
                    None => {
                        let registry = SolverRegistry::default();
                        let solver = registry
                            .create_selected(&k_red, &selection)
                            .map_err(FemError::from)?;
                        let name = solver.name().to_string();
                        (solver, name)
                    }
                };
                let factor_result = solver.factor(&k_red);
                if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                    &k_red,
                    solver.as_ref(),
                    &frame.dof_map,
                    &indep_to_global,
                ) {
                    return Err(mechanism);
                }
                factor_result?;
                (Some(solver), Some(name))
            };

            return Ok(PreparedFrameAnalysis3D {
                model: self,
                n_dof,
                dof_map: frame.dof_map.clone(),
                fixed_dofs: frame.fixed_dofs.clone(),
                prescribed_values: frame.prescribed_values.clone(),
                free_to_global: indep_to_global,
                condensation: Vec::new(),
                k_original: frame.k_original.clone(),
                factored,
                solver_name,
                master_slave: frame.master_slave.clone(),
                node_rotations: frame.node_rotations.clone(),
            });
        }

        // ── Standard free/constrained partition (no rigid links) ─────────
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for (i, &fixed) in frame.fixed_dofs.iter().enumerate() {
            if !fixed {
                global_to_free[i] = Some(free_to_global.len());
                free_to_global.push(i);
            }
        }
        let n_free = free_to_global.len();

        // Condense exactly once.  Constrained columns are not discarded: their
        // `K_fc` coefficient is recorded so a case can contribute
        // `f_f − K_fc·u_c` without touching the matrix again.
        let mut k_csr = frame.k_global.clone();
        k_csr.compress();

        let mut k_ff = if n_free > 0 {
            Some(SparseMatrix::new(n_free))
        } else {
            None
        };
        let mut condensation = Vec::new();
        if let Some(k_ff) = k_ff.as_mut() {
            let (row_ptr, csr_cols, csr_vals) = k_csr.csr_data();
            for (free_idx, &global_i) in free_to_global.iter().enumerate() {
                for idx in row_ptr[global_i]..row_ptr[global_i + 1] {
                    let global_j = csr_cols[idx];
                    let val = csr_vals[idx];
                    match global_to_free[global_j] {
                        Some(free_j) => k_ff.add(free_idx, free_j, val),
                        None => condensation.push((free_idx, global_j, val)),
                    }
                }
            }
            k_ff.compress();
        }

        // Factor exactly once.
        let (factored, solver_name) = match (k_ff.as_ref(), injected) {
            (None, _) => (None, None),
            (Some(k_ff), Some(mut solver)) => {
                let name = solver.name().to_string();
                let factor_result = solver.factor(k_ff);
                if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                    k_ff,
                    solver.as_ref(),
                    &frame.dof_map,
                    &free_to_global,
                ) {
                    return Err(mechanism);
                }
                factor_result?;
                (Some(solver), Some(name))
            }
            (Some(k_ff), None) => {
                let registry = SolverRegistry::default();
                let mut solver = registry
                    .create_selected(k_ff, &selection)
                    .map_err(FemError::from)?;
                let name = solver.name().to_string();
                let factor_result = solver.factor(k_ff);
                if let Some(mechanism) = crate::singularity::reject_if_mechanism(
                    k_ff,
                    solver.as_ref(),
                    &frame.dof_map,
                    &free_to_global,
                ) {
                    return Err(mechanism);
                }
                factor_result?;
                (Some(solver), Some(name))
            }
        };

        Ok(PreparedFrameAnalysis3D {
            model: self,
            n_dof,
            dof_map: frame.dof_map.clone(),
            fixed_dofs: frame.fixed_dofs.clone(),
            prescribed_values: frame.prescribed_values.clone(),
            free_to_global,
            condensation,
            k_original: frame.k_original.clone(),
            factored,
            solver_name,
            master_slave: None,
            node_rotations: frame.node_rotations.clone(),
        })
    }
}

/// A 3-D frame analysis context with a **pre-factored** stiffness matrix.
///
/// Created by [`FrameModel3D::prepare`] or [`FrameModel3D::prepare_with`].
/// The global stiffness is assembled, the boundary conditions condensed, and
/// `K_ff` factored **once** at construction.  Each subsequent
/// [`solve_case`](Self::solve_case) only assembles the load vector, reduces it,
/// back-substitutes, and recovers the results.
///
/// # Correctness contract
///
/// The factorisation is valid only for the geometry, sections, supports,
/// springs and releases present at `prepare()` time.  A load case may add
/// loads and may **override the value** of an existing prescribed
/// displacement, but it may not constrain a previously free DOF — that would
/// change `K_ff` and is rejected with [`FemError::InvalidInput`].
///
/// # Lifetime
///
/// Borrows the [`FrameModel3D`] that created it.  Returned results are owned,
/// so they outlive the prepared analysis.
pub struct PreparedFrameAnalysis3D<'a> {
    model: &'a FrameModel3D,
    n_dof: usize,
    /// DOF registry the factorisation was built with (system layout).
    dof_map: DofMap,
    fixed_dofs: Vec<bool>,
    prescribed_values: Vec<Option<f64>>,
    /// Global index of each free DOF (row order of `K_ff`).
    free_to_global: Vec<usize>,
    /// `(free row, constrained global column, K coefficient)` in assembly
    /// order, used to apply `−K_fc·u_c` without re-scanning the matrix.
    condensation: Vec<(usize, usize, f64)>,
    /// Unconstrained global stiffness, for reaction recovery (`R = K·u − f`).
    k_original: SparseMatrix,
    /// The factorised `K_ff`, or `None` for an all-DOF-constrained model.
    factored: Option<Box<dyn LinearSolver>>,
    solver_name: Option<String>,
    /// Master–slave transformation for rigid links, or `None` if the model
    /// has no rigid links.
    master_slave: Option<MasterSlaveTransform>,
    /// Per-node 3×3 rotation matrices for inclined supports (`None` = global).
    node_rotations: Vec<Option<[[f64; 3]; 3]>>,
}

impl std::fmt::Debug for PreparedFrameAnalysis3D<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PreparedFrameAnalysis3D")
            .field("nodes", &self.model.n_nodes())
            .field("members", &self.model.n_members())
            .field("n_dof", &self.n_dof)
            .field("n_free", &self.free_to_global.len())
            .field("solver", &self.solver_name)
            .finish_non_exhaustive()
    }
}

impl<'a> PreparedFrameAnalysis3D<'a> {
    /// Name of the factored solver backend, or `None` when every DOF was
    /// constrained (nothing needed factorising).
    pub fn solver_name(&self) -> Option<&str> {
        self.solver_name.as_deref()
    }

    /// Solve one load case using the pre-factored stiffness matrix.
    ///
    /// Only the right-hand side is assembled: nodal forces, the equivalent
    /// nodal loads of the member loads, and the consistent nodal loads of the
    /// shell pressures, shell body loads and solid body loads (via the shared
    /// [`FrameModel3D::assemble_load_vector`]).  The per-member equivalent
    /// loads are retained and passed to end-force recovery, so
    /// `member_end_forces` includes the `−f_eq_local` correction.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] / [`FemError::InvalidMember`] if a load
    /// references something that does not exist in the model;
    /// [`FemError::InvalidInput`] for a non-finite load or for a prescribed
    /// displacement on a DOF that is free in the model;
    /// [`FemError::SolverError`] if the back-substitution fails.
    pub fn solve_case(&self, case: &FrameLoadCase3D) -> Result<FrameCaseResult3D, FemError> {
        let result = self.solve_loads(
            &case.nodal_forces,
            &case.member_loads,
            &case.shell_loads,
            &case.shell_body_loads,
            &case.solid_loads,
            &case.prescribed_displacements,
        )?;
        Ok(FrameCaseResult3D {
            case: case.clone(),
            result,
            member_loads: case.member_loads.clone(),
        })
    }

    /// Solve several load cases in order, reusing the one factorisation.
    ///
    /// # Errors
    ///
    /// Propagates errors from [`Self::solve_case`].
    pub fn solve_cases(
        &self,
        cases: &[FrameLoadCase3D],
    ) -> Result<Vec<FrameCaseResult3D>, FemError> {
        let mut out = Vec::with_capacity(cases.len());
        for case in cases {
            out.push(self.solve_case(case)?);
        }
        Ok(out)
    }

    /// Solve a load combination with **one** back-substitution.
    ///
    /// The right-hand sides of the participating cases are merged as
    /// `f = Σ factor_i · f_i` (nodal, equivalent member, consistent shell
    /// pressure / shell body and solid body loads) before reduction, then
    /// solved once.  This is
    /// algebraically identical to superposing the individual case results, but
    /// touches the solver once.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if a term index is out of range or a factor
    /// is not finite, or if a participating case prescribes displacements
    /// (a combination cannot merge distinct prescribed-displacement fields;
    /// this mirrors the 2-D `LoadCombination` restriction).  Also propagates
    /// [`Self::solve_case`] errors.
    pub fn solve_combination(
        &self,
        combo: &FrameLoadCombination3D,
        cases: &[FrameLoadCase3D],
    ) -> Result<FrameCombinationResult3D, FemError> {
        if combo.terms.is_empty() {
            return Err(FemError::InvalidInput(format!(
                "load combination '{}' has no terms",
                combo.name
            )));
        }

        let mut nodal_forces = Vec::new();
        let mut member_loads = Vec::new();
        let mut shell_loads = Vec::new();
        let mut shell_body_loads = Vec::new();
        let mut solid_loads = Vec::new();
        for (term, &(case_index, factor)) in combo.terms.iter().enumerate() {
            if !factor.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "combination '{}' term {term} has a non-finite factor: {factor}",
                    combo.name
                )));
            }
            let case = cases.get(case_index).ok_or_else(|| {
                FemError::InvalidInput(format!(
                    "combination '{}' term {term} references case {case_index} but only {} \
                     cases were supplied",
                    combo.name,
                    cases.len()
                ))
            })?;
            if !case.prescribed_displacements.is_empty() {
                return Err(FemError::InvalidInput(format!(
                    "load case '{}' in combination '{}' prescribes displacements; a \
                     combination cannot merge prescribed-displacement fields — solve the \
                     cases individually instead",
                    case.name, combo.name
                )));
            }
            for &(node, dof, value) in &case.nodal_forces {
                nodal_forces.push((node, dof, factor * value));
            }
            for load in &case.member_loads {
                member_loads.push(load.scaled(factor)?);
            }
            for load in &case.shell_loads {
                shell_loads.push(FrameShellLoad {
                    shell: load.shell,
                    pressure: factor * load.pressure,
                });
            }
            for load in &case.shell_body_loads {
                shell_body_loads.push(FrameShellBodyLoad {
                    shell: load.shell,
                    direction: load.direction,
                    magnitude: factor * load.magnitude,
                });
            }
            for load in &case.solid_loads {
                solid_loads.push(FrameSolidLoad {
                    element: load.element,
                    direction: load.direction,
                    magnitude: factor * load.magnitude,
                });
            }
        }

        let result = self.solve_loads(
            &nodal_forces,
            &member_loads,
            &shell_loads,
            &shell_body_loads,
            &solid_loads,
            &[],
        )?;
        Ok(FrameCombinationResult3D {
            combination: combo.clone(),
            result,
            member_loads,
        })
    }

    /// Solve every case, then every combination, sharing one factorisation.
    ///
    /// # Errors
    ///
    /// Propagates errors from [`Self::solve_cases`] and
    /// [`Self::solve_combination`].
    pub fn solve_all(
        &self,
        cases: &[FrameLoadCase3D],
        combos: &[FrameLoadCombination3D],
    ) -> Result<FrameCaseSet3D, FemError> {
        let case_results = self.solve_cases(cases)?;
        let mut combinations = Vec::with_capacity(combos.len());
        for combo in combos {
            combinations.push(self.solve_combination(combo, cases)?);
        }
        Ok(FrameCaseSet3D {
            cases: case_results,
            combinations,
        })
    }

    fn transform_back_to_global(
        &self,
        u_global: &mut [f64],
        f_global: &mut [f64],
        k_original: &mut SparseMatrix,
    ) {
        transform_back_to_global_impl(
            &self.node_rotations,
            &self.dof_map,
            self.n_dof,
            u_global,
            f_global,
            k_original,
        );
    }

    /// Shared solve path: assemble RHS → reduce → back-substitute → recover.
    fn solve_loads(
        &self,
        nodal_forces: &[(usize, usize, f64)],
        member_loads: &[FrameMemberLoad],
        shell_loads: &[FrameShellLoad],
        shell_body_loads: &[FrameShellBodyLoad],
        solid_loads: &[FrameSolidLoad],
        prescribed: &[(usize, usize, f64)],
    ) -> Result<FrameAnalysisResult3D, FemError> {
        let n_nodes = self.model.n_nodes();

        for &(node, dof, value) in nodal_forces {
            if node >= n_nodes {
                return Err(FemError::InvalidNode(format!(
                    "nodal load references node {node} out of bounds (max {})",
                    n_nodes.saturating_sub(1)
                )));
            }
            if dof > 5 {
                return Err(FemError::InvalidInput(format!(
                    "nodal load at node {node} has dof {dof}, expected 0..=5"
                )));
            }
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "nodal load at node {node}, dof {dof} is non-finite: {value}"
                )));
            }
        }

        // Prescribed values may override an existing constraint's value, but
        // may not constrain a free DOF: that would change K_ff.
        let mut prescribed_values = self.prescribed_values.clone();
        for &(node, dof, value) in prescribed {
            if node >= n_nodes {
                return Err(FemError::InvalidNode(format!(
                    "prescribed displacement references node {node} out of bounds (max {})",
                    n_nodes.saturating_sub(1)
                )));
            }
            if dof > 5 {
                return Err(FemError::InvalidInput(format!(
                    "prescribed displacement at node {node} has dof {dof}, expected 0..=5"
                )));
            }
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "prescribed displacement at node {node}, dof {dof} is non-finite: {value}"
                )));
            }
            if !self.dof_map.has_dof(node, dof) {
                return Err(FemError::InvalidInput(format!(
                    "prescribed displacement at node {node}, DOF {dof} ({}): the node \
                     carries {} DOFs (translations only, claimed by a solid element) — \
                     that rotational DOF does not exist",
                    Dof3D::ALL[dof].name(),
                    self.dof_map.node_dof_count(node)
                )));
            }
            let idx = self.dof_map.index(node, dof);
            if !self.fixed_dofs[idx] {
                return Err(FemError::InvalidInput(format!(
                    "prescribed displacement at node {node} DOF {dof} constrains a previously \
                     free DOF; this changes K_ff and cannot reuse a cached factorisation — use \
                     FrameModel3D::solve instead of PreparedFrameAnalysis3D::solve_case"
                )));
            }
            prescribed_values[idx] = Some(value);
        }

        // RHS assembly — the only per-case global-sized work.
        let (f_global, member_equiv_loads) = self.model.assemble_load_vector(
            nodal_forces,
            member_loads,
            shell_loads,
            shell_body_loads,
            solid_loads,
            &self.dof_map,
        )?;

        // ── Master–slave path (rigid links) ──────────────────────────────
        if let Some(ms) = &self.master_slave {
            let c = ms.known_vector(&self.fixed_dofs, &prescribed_values, self.n_dof);
            let kc = self.k_original.matvec(&c);
            let f_red = ms.reduced_load(&f_global, &kc);

            let n_indep = ms.n_indep;
            let mut u_global = if n_indep == 0 {
                c
            } else {
                let solver = self.factored.as_ref().ok_or_else(|| {
                    FemError::InvalidModel(
                        "prepared 3-D analysis has independent DOFs but no factorisation"
                            .to_string(),
                    )
                })?;
                let u_indep = solver.solve(&f_red)?;

                for &v in &u_indep {
                    if !v.is_finite() {
                        return Err(FemError::SolverError {
                            source: section_properties::fea::solver::SolverError::SingularMatrix(
                                "solution contains non-finite values".to_string(),
                            ),
                            message: "linear solve produced NaN or infinity".to_string(),
                        });
                    }
                }

                ms.reconstruct(&u_indep, &c)
            };

            let mut k_orig = self.k_original.clone();
            let mut f_glob = f_global.clone();
            self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_orig);
            return recover_frame_result_3d(
                self.model,
                &self.dof_map,
                &self.fixed_dofs,
                &k_orig,
                u_global,
                &f_glob,
                &member_equiv_loads,
            );
        }

        // ── Standard free/constrained partition (no rigid links) ─────────
        let mut u_global = vec![0.0; self.n_dof];
        let n_free = self.free_to_global.len();

        if n_free == 0 {
            // All DOFs constrained: no system to solve, use prescribed values.
            for (i, u_slot) in u_global.iter_mut().enumerate() {
                if self.fixed_dofs[i] {
                    *u_slot = prescribed_values[i].unwrap_or(0.0);
                }
            }
        } else {
            let mut f_reduced = vec![0.0; n_free];
            for (free_idx, &global_i) in self.free_to_global.iter().enumerate() {
                f_reduced[free_idx] = f_global[global_i];
            }
            // Same operation order as `FrameSolver3D::solve`: per row, subtract
            // each constrained column's `K·u_c` in CSR order.
            for &(free_idx, global_j, val) in &self.condensation {
                let u_c = prescribed_values[global_j].unwrap_or(0.0);
                f_reduced[free_idx] -= val * u_c;
            }

            let solver = self.factored.as_ref().ok_or_else(|| {
                FemError::InvalidModel(
                    "prepared 3-D analysis has free DOFs but no factorisation".to_string(),
                )
            })?;
            let u_free = solver.solve(&f_reduced)?;

            for &v in &u_free {
                if !v.is_finite() {
                    return Err(FemError::SolverError {
                        source: section_properties::fea::solver::SolverError::SingularMatrix(
                            "solution contains non-finite values".to_string(),
                        ),
                        message: "linear solve produced NaN or infinity".to_string(),
                    });
                }
            }

            for (free_idx, &global_idx) in self.free_to_global.iter().enumerate() {
                u_global[global_idx] = u_free[free_idx];
            }
            for (i, u_slot) in u_global.iter_mut().enumerate() {
                if self.fixed_dofs[i] {
                    *u_slot = prescribed_values[i].unwrap_or(0.0);
                }
            }
        }

        let mut k_orig = self.k_original.clone();
        let mut f_glob = f_global.clone();
        self.transform_back_to_global(&mut u_global, &mut f_glob, &mut k_orig);
        recover_frame_result_3d(
            self.model,
            &self.dof_map,
            &self.fixed_dofs,
            &k_orig,
            u_global,
            &f_glob,
            &member_equiv_loads,
        )
    }
}

/// Invert a small dense square matrix (Gauss–Jordan, partial pivoting).
///
/// Used only by the end-release static condensation, where the matrix is the
/// ≤6×6 released-rotation block of a 3-D frame element's local stiffness —
/// positive definite for any physically valid section.  `None` means the
/// block was singular (degenerate section); the callers then fall back to a
/// zero matrix and the resulting non-finite response is surfaced by the
/// solver's finiteness checks.
fn invert_dense(a: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let n = a.len();
    if n == 0 || a.iter().any(|row| row.len() != n) {
        return None;
    }
    let mut m: Vec<Vec<f64>> = a
        .iter()
        .enumerate()
        .map(|(i, row)| {
            let mut r = row.clone();
            r.extend((0..n).map(|j| if i == j { 1.0 } else { 0.0 }));
            r
        })
        .collect();
    for col in 0..n {
        let mut pivot = col;
        for r in col + 1..n {
            if m[r][col].abs() > m[pivot][col].abs() {
                pivot = r;
            }
        }
        if m[pivot][col].abs() < 1e-300 {
            return None;
        }
        m.swap(col, pivot);
        let d = m[col][col];
        for v in m[col].iter_mut() {
            *v /= d;
        }
        for r in 0..n {
            if r != col && m[r][col] != 0.0 {
                let f = m[r][col];
                for c in 0..2 * n {
                    m[r][c] -= f * m[col][c];
                }
            }
        }
    }
    Some(m.iter().map(|row| row[n..].to_vec()).collect())
}

// ---------------------------------------------------------------------------
// Analysis result
// ---------------------------------------------------------------------------

/// Result of a 3D frame analysis: displacements, reactions, and member end
/// forces.
///
/// This is an **owned snapshot** — it does not borrow the solver or model.
///
/// # Displacements
///
/// Full vector `[ux, uy, uz, rx, ry, rz]` per node, in global coordinates.
/// Access via [`displacement`](Self::displacement) with a [`Dof3D`].
///
/// # Reactions
///
/// `R = K·u − F` (global), laid out `[Rx, Ry, Rz, Mx, My, Mz]` per node.
/// Reactions at **free** DOFs are zero by construction (equilibrium).
///
/// # Member end forces
///
/// 12 values per member in **local** coordinates:
/// `[fx_i, fy_i, fz_i, mx_i, my_i, mz_i, fx_j, fy_j, fz_j, mx_j, my_j, mz_j]`.
///
/// These are the forces that the nodes exert **on the member** (element end
/// actions). At a constrained node, they match the support reactions
/// (transformed to local axes). At a loaded node, they match the applied
/// loads (transformed to local axes).
///
/// Computed as `f_local = K_local · T · u_global − f_eq_local`, where
/// `f_eq_local` is the local equivalent nodal load vector from distributed
/// member loads (zero if no member loads are applied).
///
/// Global end forces are available via
/// [`member_end_forces_global`](Self::member_end_forces_global), which
/// transforms local forces using the member's orientation data stored in
/// [`member_ref_vecs`](Self::member_ref_vecs).
///
/// # Member orientation
///
/// Each member's reference orientation vector is retained in
/// `member_ref_vecs`, enabling deterministic reconstruction of the local
/// coordinate system via [`member_local_axes`](Self::member_local_axes).
/// Combined with `node_coords` and `member_nodes`, this provides complete
/// post-processing capability without requiring the original model.
#[derive(Debug, Clone)]
pub struct FrameAnalysisResult3D {
    /// Full displacement vector `[ux, uy, uz, rx, ry, rz]` per node.
    pub displacements: Vec<f64>,
    /// Global reactions `[Rx, Ry, Rz, Mx, My, Mz]` per node.
    pub reactions: Vec<f64>,
    /// Member end forces (12 per member, local coordinates).
    pub member_end_forces: Vec<[f64; 12]>,
    /// Elastic-link local forces (6 per spring, local axes).
    pub spring_forces: Vec<[f64; 6]>,
    /// Grounded-spring forces (`−k·u`, one per grounded spring).
    pub ground_spring_forces: Vec<f64>,
    /// Node coordinates snapshot `(x, y, z)`.
    pub node_coords: Vec<(f64, f64, f64)>,
    /// Member node connectivity `(node_i, node_j)`.
    pub member_nodes: Vec<(usize, usize)>,
    /// Member reference orientation vectors (one per member).
    pub member_ref_vecs: Vec<[f64; 3]>,
    /// Constrained DOFs as `(node_idx, dof)`.
    pub constrained_dofs: Vec<(usize, usize)>,
    /// Number of nodes.
    pub n_nodes: usize,
    /// Number of members.
    pub n_members: usize,
}

impl FrameAnalysisResult3D {
    /// Displacement of a single DOF at `node_idx`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    pub fn displacement(&self, node_idx: usize, dof: Dof3D) -> Result<f64, FemError> {
        if node_idx >= self.n_nodes {
            return Err(FemError::InvalidNode(format!(
                "node index {node_idx} out of bounds (max {})",
                self.n_nodes.saturating_sub(1)
            )));
        }
        Ok(self.displacements[node_idx * 6 + dof.index()])
    }

    /// Reaction at a single DOF at `node_idx`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node_idx` is out of bounds.
    pub fn reaction(&self, node_idx: usize, dof: Dof3D) -> Result<f64, FemError> {
        if node_idx >= self.n_nodes {
            return Err(FemError::InvalidNode(format!(
                "node index {node_idx} out of bounds (max {})",
                self.n_nodes.saturating_sub(1)
            )));
        }
        Ok(self.reactions[node_idx * 6 + dof.index()])
    }

    /// Member end forces (12 local values) for `member_idx`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    pub fn member_end_forces(&self, member_idx: usize) -> Result<&[f64; 12], FemError> {
        if member_idx >= self.n_members {
            return Err(FemError::InvalidMember(format!(
                "member index {member_idx} out of bounds (max {})",
                self.n_members.saturating_sub(1)
            )));
        }
        Ok(&self.member_end_forces[member_idx])
    }

    /// Compute the orthonormal local-axis triple `(x_hat, y_hat, z_hat)` for
    /// `member_idx` from the stored node coordinates and reference vector.
    ///
    /// Uses the same convention as
    /// [`FrameElement3D::local_axes`](crate::frame3d::FrameElement3D::local_axes):
    ///
    /// 1. `x_hat = (p_j − p_i) / L`
    /// 2. `z_hat = (x_hat × ref) / |x_hat × ref|`
    /// 3. `y_hat = z_hat × x_hat`
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::ZeroLengthMember`] if the member has zero length.
    /// [`FemError::InvalidInput`] if the reference vector is parallel to the
    /// member axis.
    #[allow(clippy::type_complexity)]
    pub fn member_local_axes(
        &self,
        member_idx: usize,
    ) -> Result<([f64; 3], [f64; 3], [f64; 3]), FemError> {
        if member_idx >= self.n_members {
            return Err(FemError::InvalidMember(format!(
                "member index {member_idx} out of bounds (max {})",
                self.n_members.saturating_sub(1)
            )));
        }
        let (ni, nj) = self.member_nodes[member_idx];
        let pi = self.node_coords[ni];
        let pj = self.node_coords[nj];
        let ref_vec = self.member_ref_vecs[member_idx];

        let dx = pj.0 - pi.0;
        let dy = pj.1 - pi.1;
        let dz = pj.2 - pi.2;
        let l = dx.hypot(dy).hypot(dz);
        if l <= 0.0 {
            return Err(FemError::ZeroLengthMember(format!(
                "member {member_idx} has zero length"
            )));
        }

        let x_hat = [dx / l, dy / l, dz / l];

        let cross = [
            x_hat[1] * ref_vec[2] - x_hat[2] * ref_vec[1],
            x_hat[2] * ref_vec[0] - x_hat[0] * ref_vec[2],
            x_hat[0] * ref_vec[1] - x_hat[1] * ref_vec[0],
        ];
        let cross_norm = cross[0].hypot(cross[1]).hypot(cross[2]);
        let ref_norm = ref_vec[0].hypot(ref_vec[1]).hypot(ref_vec[2]);
        let sin_angle = cross_norm / ref_norm;
        if sin_angle < PARALLEL_TOL {
            return Err(FemError::InvalidInput(format!(
                "ref_vec is parallel to member axis; sin(angle) = {sin_angle:.3e}"
            )));
        }

        let z_hat = [
            cross[0] / cross_norm,
            cross[1] / cross_norm,
            cross[2] / cross_norm,
        ];
        let y_hat = [
            z_hat[1] * x_hat[2] - z_hat[2] * x_hat[1],
            z_hat[2] * x_hat[0] - z_hat[0] * x_hat[2],
            z_hat[0] * x_hat[1] - z_hat[1] * x_hat[0],
        ];

        Ok((x_hat, y_hat, z_hat))
    }

    /// Member end forces in **global** coordinates for `member_idx`.
    ///
    /// Returns 12 values:
    /// `[Fx_i, Fy_i, Fz_i, Mx_i, My_i, Mz_i, Fx_j, Fy_j, Fz_j, Mx_j, My_j, Mz_j]`
    /// in global axes.
    ///
    /// The transformation is `f_global = Rᵀ · f_local` applied independently
    /// to each 3-component group (force and moment at each end), where `R` is
    /// the 3×3 direction cosine matrix whose rows are the local axes in global
    /// coordinates. Equivalently, each global 3-vector is the linear
    /// combination `f[0]·x_hat + f[1]·y_hat + f[2]·z_hat`.
    ///
    /// # Local vs global
    ///
    /// - **Local** ([`member_end_forces`](Self::member_end_forces)):
    ///   `fx` = axial, `fy`/`fz` = transverse shear, `mx` = torsion,
    ///   `my`/`mz` = bending moments. Directly meaningful for engineering
    ///   interpretation.
    /// - **Global** (this method): forces and moments resolved along global
    ///   X/Y/Z axes. Needed for nodal equilibrium checks and visualization.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidMember`] if `member_idx` is out of bounds.
    /// [`FemError::ZeroLengthMember`] or [`FemError::InvalidInput`] if the
    /// stored geometry is degenerate (should not occur for a result from a
    /// successful solve).
    pub fn member_end_forces_global(&self, member_idx: usize) -> Result<[f64; 12], FemError> {
        let f_local = self.member_end_forces(member_idx)?;
        let (x_hat, y_hat, z_hat) = self.member_local_axes(member_idx)?;

        let mut f_global = [0.0f64; 12];
        for block in 0..4 {
            let off = block * 3;
            for i in 0..3 {
                f_global[off + i] = f_local[off] * x_hat[i]
                    + f_local[off + 1] * y_hat[i]
                    + f_local[off + 2] * z_hat[i];
            }
        }
        Ok(f_global)
    }
}
