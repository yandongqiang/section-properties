//! 3-D solid (continuum) elements for the frame solver.
//!
//! A [`SolidElement3D`] is an isoparametric hexahedron / wedge / tetrahedron
//! with **three translational DOFs per node** internally.  For assembly into
//! [`FrameModel3D`](crate::FrameModel3D) (six DOFs per node, shared with
//! frame members and shells) the element matrices are expanded to `6n × 6n`
//! with zero rotational rows/columns; the model adds a small rotational
//! penalty diagonal at solid-only nodes so such models still solve (see
//! `frame3d_solid`).  The material is homogeneous isotropic linear elastic
//! (`E`, `ν`, density `ρ`); stresses are reported in **global axes**.
//!
//! # Element kinds and node ordering
//!
//! - [`SolidKind::Hex8`] — 8-node trilinear hexahedron.  Nodes `0..4` are
//!   the bottom quad (`ζ = −1`) counter-clockwise seen from `+ζ`, nodes
//!   `4..8` the top quad (`ζ = +1`) in the same rotational order, node
//!   `4 + i` above node `i`:
//!   `0:(−,−,−) 1:(+,−,−) 2:(+,+,−) 3:(−,+,−) 4:(−,−,+) 5:(+,−,+) 6:(+,+,+) 7:(−,+,+)`
//!   in natural coordinates `(ξ, η, ζ) ∈ [−1, 1]³`.
//! - [`SolidKind::Wedge6`] — 6-node triangular prism.  Nodes `0..3` are the
//!   bottom triangle (`t = −1`) counter-clockwise seen from `+t`, nodes
//!   `3..6` the top triangle (`t = +1`), node `3 + i` above node `i`.
//! - [`SolidKind::Tet4`] — 4-node linear tetrahedron (constant strain).
//!   The ordering must give a positive volume:
//!   `(p₁−p₀)·((p₂−p₀)×(p₃−p₀)) > 0`, i.e. `0,1,2` counter-clockwise seen
//!   from node `3`.
//! - [`SolidKind::Tet10`] — 10-node quadratic tetrahedron: corners `0..4`
//!   as Tet4, then mid-edge nodes `4:(0,1) 5:(1,2) 6:(2,0) 7:(0,3) 8:(1,3)
//!   9:(2,3)` (the Abaqus C3D10 convention).
//!
//! Faces are numbered per kind by [`SolidElement3D::faces`]; every face's
//! nodes are counter-clockwise seen from **outside** the element, so the
//! face normal from the node order points outward.
//!
//! # Integration
//!
//! - Hex8 [`SolidIntegration::Full`] (default): `2×2×2` Gauss — the
//!   standard fully-integrated trilinear brick (somewhat stiff in bending /
//!   near-incompressible states: shear and volumetric locking).
//! - Hex8 [`SolidIntegration::Reduced`]: one Gauss point at the centre.
//!   This relieves locking but admits 12 hourglass (zero-energy) modes; a
//!   Flanagan–Belytschko hourglass stabilization is therefore added by
//!   default (see [`SolidElement3D::with_hourglass_factor`]).  The
//!   stabilization is orthogonal to rigid and constant-strain fields, so
//!   the patch test is unaffected; its coefficient is approximate
//!   (bending-matched for a cube), so reduced-integration bending stiffness
//!   should be treated as approximate.  Setting the factor to `0` disables
//!   stabilization and the element (and usually the model) becomes
//!   singular / hourglass-prone — not recommended.
//! - Wedge6: 3-point triangle × 2-point Gauss (6 points).  Tet4: 1 point
//!   (exact).  Tet10: 4-point rule (degree-2 exact).  The integration
//!   option only affects Hex8.
//!
//! Loads, mass and volume always use the full quadrature rule, regardless
//! of the stiffness integration option.
//!
//! # Sign conventions
//!
//! - Stress/strain vectors: `[σxx, σyy, σzz, τxy, τyz, τzx]` / engineering
//!   `[εxx, εyy, εzz, γxy, γyz, γzx]`, tension positive, global axes.
//! - Face pressure `p`: **positive `p` acts inward** (compression), i.e.
//!   traction `t = −p·n` with `n` the outward face normal.  A positive
//!   pressure on all faces is hydrostatic compression `σ = −p·I`.
//! - Body force / self-weight: force per volume `b = ρ·g`, `g` the gravity
//!   acceleration vector in global axes (e.g. `[0, 0, −9.80665]`).
//! - Mass: consistent (`ρ∫NᵢNⱼ dV`) or lumped (equal shares `ρV/n` per
//!   node — row-sum lumping would give negative corner masses for Tet10),
//!   translational only; rotational mass is zero.

use crate::beam_fem::FemError;

/// Rotational penalty factor: the model adds
/// `ROTATIONAL_PENALTY_FACTOR · E · L³` (`L = V^(1/3)`) to each rotational
/// diagonal of a solid-only node.  Solids carry no rotational stiffness, so
/// without this the 6-DOF system would be singular at such nodes; the
/// penalty is uncoupled from the translations and (with no applied nodal
/// moment) leaves translational results unchanged.
pub const ROTATIONAL_PENALTY_FACTOR: f64 = 1.0e-6;

/// Default hourglass stabilization factor (see
/// [`SolidElement3D::with_hourglass_factor`]).
pub const DEFAULT_HOURGLASS_FACTOR: f64 = 0.125;

/// Solid element shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SolidKind {
    /// 8-node trilinear hexahedron (bottom quad CCW, then top quad).
    Hex8,
    /// 6-node triangular prism (bottom triangle CCW, then top triangle).
    Wedge6,
    /// 4-node linear tetrahedron (positive-volume ordering).
    Tet4,
    /// 10-node quadratic tetrahedron (corners, then mid-edge nodes).
    Tet10,
}

impl SolidKind {
    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        match self {
            Self::Hex8 => 8,
            Self::Wedge6 => 6,
            Self::Tet4 => 4,
            Self::Tet10 => 10,
        }
    }

    /// Number of faces.
    pub fn n_faces(&self) -> usize {
        self.faces().len()
    }

    /// Face node lists (local node indices, counter-clockwise seen from
    /// outside, so the implied normal points outward).
    ///
    /// - Hex8: `0` bottom `ζ=−1`, `1` top `ζ=+1`, `2` `η=−1`, `3` `ξ=+1`,
    ///   `4` `η=+1`, `5` `ξ=−1`.
    /// - Wedge6: `0` bottom `t=−1`, `1` top `t=+1`, `2` side over edge
    ///   `0–1`, `3` side over edge `1–2`, `4` side over edge `2–0`.
    /// - Tet4 / Tet10: face `i` is opposite corner `i` (Tet10 faces list
    ///   the 3 corners then the 3 mid-edge nodes of edges
    ///   `c₀c₁, c₁c₂, c₂c₀`).
    pub fn faces(&self) -> &'static [&'static [usize]] {
        match self {
            Self::Hex8 => &[
                &[0, 3, 2, 1],
                &[4, 5, 6, 7],
                &[0, 1, 5, 4],
                &[1, 2, 6, 5],
                &[2, 3, 7, 6],
                &[3, 0, 4, 7],
            ],
            Self::Wedge6 => &[
                &[0, 2, 1],
                &[3, 4, 5],
                &[0, 1, 4, 3],
                &[1, 2, 5, 4],
                &[2, 0, 3, 5],
            ],
            Self::Tet4 => &[&[1, 2, 3], &[0, 3, 2], &[0, 1, 3], &[0, 2, 1]],
            Self::Tet10 => &[
                &[1, 2, 3, 5, 9, 8],
                &[0, 3, 2, 7, 9, 6],
                &[0, 1, 3, 4, 8, 7],
                &[0, 2, 1, 6, 5, 4],
            ],
        }
    }
}

/// Stiffness integration rule (only affects [`SolidKind::Hex8`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SolidIntegration {
    /// Full integration (Hex8: `2×2×2` Gauss).
    #[default]
    Full,
    /// Reduced integration (Hex8: 1 point + hourglass stabilization).
    Reduced,
}

/// A solid load stored in the model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SolidLoad {
    /// Uniform pressure `p` (force / area, positive inward) on one face
    /// of one solid.
    FacePressure {
        /// Solid index.
        solid: usize,
        /// Face index (see [`SolidKind::faces`]).
        face: usize,
        /// Pressure intensity; positive acts inward (compression).
        p: f64,
    },
    /// Self-weight of every solid: body force `ρ·g` per volume, `g` the
    /// gravity acceleration vector in global axes.
    SelfWeight {
        /// Gravity acceleration vector (global).
        gravity: [f64; 3],
    },
}

/// Stress/strain results at one point of a solid (global axes).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SolidPointResult {
    /// `[σxx, σyy, σzz, τxy, τyz, τzx]`, tension positive.
    pub stress: [f64; 6],
    /// Engineering strain `[εxx, εyy, εzz, γxy, γyz, γzx]`.
    pub strain: [f64; 6],
    /// von Mises equivalent stress.
    pub von_mises: f64,
    /// Principal stresses, descending (`σ₁ ≥ σ₂ ≥ σ₃`).
    pub principal: [f64; 3],
    /// Mean (hydrostatic) stress `(σxx+σyy+σzz)/3`.
    pub mean_stress: f64,
}

impl SolidPointResult {
    /// Build from a stress and strain vector (computes von Mises,
    /// principal and mean stress).
    pub fn from_stress_strain(stress: [f64; 6], strain: [f64; 6]) -> Self {
        let [sx, sy, sz, txy, tyz, tzx] = stress;
        let von_mises = (0.5 * ((sx - sy).powi(2) + (sy - sz).powi(2) + (sz - sx).powi(2))
            + 3.0 * (txy * txy + tyz * tyz + tzx * tzx))
            .max(0.0)
            .sqrt();
        Self {
            stress,
            strain,
            von_mises,
            principal: principal_stresses(stress),
            mean_stress: (sx + sy + sz) / 3.0,
        }
    }

    /// Value of one component.
    pub fn value(&self, c: SolidComponent) -> f64 {
        match c {
            SolidComponent::Sxx => self.stress[0],
            SolidComponent::Syy => self.stress[1],
            SolidComponent::Szz => self.stress[2],
            SolidComponent::Sxy => self.stress[3],
            SolidComponent::Syz => self.stress[4],
            SolidComponent::Szx => self.stress[5],
            SolidComponent::VonMises => self.von_mises,
            SolidComponent::Principal1 => self.principal[0],
            SolidComponent::Principal2 => self.principal[1],
            SolidComponent::Principal3 => self.principal[2],
            SolidComponent::MeanStress => self.mean_stress,
        }
    }
}

/// A scalar solid result component (for contours / nodal averaging).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SolidComponent {
    /// `σxx`.
    Sxx,
    /// `σyy`.
    Syy,
    /// `σzz`.
    Szz,
    /// `τxy`.
    Sxy,
    /// `τyz`.
    Syz,
    /// `τzx`.
    Szx,
    /// von Mises equivalent stress.
    VonMises,
    /// Largest principal stress `σ₁`.
    Principal1,
    /// Middle principal stress `σ₂`.
    Principal2,
    /// Smallest principal stress `σ₃`.
    Principal3,
    /// Mean (hydrostatic) stress.
    MeanStress,
}

impl SolidComponent {
    /// All components, in declaration order.
    pub const ALL: [SolidComponent; 11] = [
        Self::Sxx,
        Self::Syy,
        Self::Szz,
        Self::Sxy,
        Self::Syz,
        Self::Szx,
        Self::VonMises,
        Self::Principal1,
        Self::Principal2,
        Self::Principal3,
        Self::MeanStress,
    ];
}

/// Results of one solid element.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SolidResult {
    /// Element node indices.
    pub nodes: Vec<usize>,
    /// Element kind.
    pub kind: Option<SolidKind>,
    /// Volume centroid (global coordinates).
    pub centroid: [f64; 3],
    /// Element volume.
    pub volume: f64,
    /// Values at the element centroid (natural centre).
    pub at_centroid: SolidPointResult,
    /// Values at the nodes (same order as `nodes`).  Hex8 full
    /// integration: extrapolated from the `2×2×2` Gauss points; Hex8
    /// reduced: the centroid value at every node; other kinds: evaluated
    /// directly at the nodes.
    pub at_nodes: Vec<SolidPointResult>,
}

/// Linear combination `Σ fᵢ·rᵢ` of solid results of the same model
/// (load-case superposition).  Stress/strain are combined linearly; von
/// Mises / principal / mean values are recomputed.  Returns an empty
/// vector when the inputs do not describe the same elements.
pub fn combine_solid_results(items: &[(&[SolidResult], f64)]) -> Vec<SolidResult> {
    let Some((first, _)) = items.first() else {
        return Vec::new();
    };
    if items.iter().any(|(r, _)| r.len() != first.len()) {
        return Vec::new();
    }
    let combine = |pts: &[(&SolidPointResult, f64)]| {
        let mut stress = [0.0; 6];
        let mut strain = [0.0; 6];
        for (p, f) in pts {
            for a in 0..6 {
                stress[a] += f * p.stress[a];
                strain[a] += f * p.strain[a];
            }
        }
        SolidPointResult::from_stress_strain(stress, strain)
    };
    let mut out: Vec<SolidResult> = first.to_vec();
    for (e, o) in out.iter_mut().enumerate() {
        let cents: Vec<(&SolidPointResult, f64)> =
            items.iter().map(|(r, f)| (&r[e].at_centroid, *f)).collect();
        if items
            .iter()
            .any(|(r, _)| r[e].nodes != o.nodes || r[e].at_nodes.len() != o.at_nodes.len())
        {
            return Vec::new();
        }
        o.at_centroid = combine(&cents);
        for (i, node_pt) in o.at_nodes.iter_mut().enumerate() {
            let pts: Vec<(&SolidPointResult, f64)> =
                items.iter().map(|(r, f)| (&r[e].at_nodes[i], *f)).collect();
            *node_pt = combine(&pts);
        }
    }
    out
}

/// Principal stresses (descending) of `[σxx, σyy, σzz, τxy, τyz, τzx]`.
pub fn principal_stresses(stress: [f64; 6]) -> [f64; 3] {
    let [sx, sy, sz, txy, tyz, tzx] = stress;
    // Symmetric 3x3 eigenvalues by the trigonometric method (Smith 1961).
    let p1 = txy * txy + tyz * tyz + tzx * tzx;
    if p1 == 0.0 {
        let mut d = [sx, sy, sz];
        d.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
        return d;
    }
    let q = (sx + sy + sz) / 3.0;
    let p2 = (sx - q).powi(2) + (sy - q).powi(2) + (sz - q).powi(2) + 2.0 * p1;
    let p = (p2 / 6.0).sqrt();
    // B = (1/p) (A - q I); det(B)/2 clamped to [-1, 1].
    let b = [
        [(sx - q) / p, txy / p, tzx / p],
        [txy / p, (sy - q) / p, tyz / p],
        [tzx / p, tyz / p, (sz - q) / p],
    ];
    let det = b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1])
        - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
        + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]);
    let phi = if det <= -2.0 {
        std::f64::consts::PI / 3.0
    } else if det >= 2.0 {
        0.0
    } else {
        (det / 2.0).acos() / 3.0
    };
    let s1 = q + 2.0 * p * phi.cos();
    let s3 = q + 2.0 * p * (phi + 2.0 * std::f64::consts::PI / 3.0).cos();
    let s2 = 3.0 * q - s1 - s3;
    [s1, s2, s3]
}

// ---------------------------------------------------------------------------
// Element
// ---------------------------------------------------------------------------

/// A 3-D solid element (see the [module docs](self) for node ordering,
/// integration and sign conventions).
#[derive(Debug, Clone, PartialEq)]
pub struct SolidElement3D {
    nodes: [usize; 10],
    kind: SolidKind,
    e: f64,
    nu: f64,
    density: f64,
    integration: SolidIntegration,
    hourglass_factor: f64,
}

impl SolidElement3D {
    fn build(
        kind: SolidKind,
        nodes: &[usize],
        e: f64,
        nu: f64,
        density: f64,
    ) -> Result<Self, FemError> {
        if !(e.is_finite() && e > 0.0) {
            return Err(FemError::InvalidInput(format!(
                "solid elastic modulus must be finite and > 0, got {e}"
            )));
        }
        if !(nu.is_finite() && nu > -1.0 && nu < 0.5) {
            return Err(FemError::InvalidInput(format!(
                "solid Poisson ratio must satisfy -1 < ν < 0.5, got {nu}"
            )));
        }
        if !(density.is_finite() && density >= 0.0) {
            return Err(FemError::InvalidInput(format!(
                "solid density must be finite and ≥ 0, got {density}"
            )));
        }
        for a in 0..nodes.len() {
            for b in a + 1..nodes.len() {
                if nodes[a] == nodes[b] {
                    return Err(FemError::InvalidInput(format!(
                        "solid element repeats node {}",
                        nodes[a]
                    )));
                }
            }
        }
        let mut nn = [0usize; 10];
        nn[..nodes.len()].copy_from_slice(nodes);
        Ok(Self {
            nodes: nn,
            kind,
            e,
            nu,
            density,
            integration: SolidIntegration::Full,
            hourglass_factor: DEFAULT_HOURGLASS_FACTOR,
        })
    }

    /// 8-node hexahedron: bottom quad CCW seen from above, then top quad.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for `E ≤ 0`, `ν ∉ (−1, 0.5)`, `ρ < 0`,
    /// non-finite values or repeated nodes.
    #[allow(non_snake_case)]
    pub fn hex8(nodes: [usize; 8], E: f64, nu: f64, density: f64) -> Result<Self, FemError> {
        Self::build(SolidKind::Hex8, &nodes, E, nu, density)
    }

    /// 6-node wedge (triangular prism): bottom triangle CCW seen from
    /// above, then top triangle.
    ///
    /// # Errors
    ///
    /// As [`hex8`](Self::hex8).
    #[allow(non_snake_case)]
    pub fn wedge6(nodes: [usize; 6], E: f64, nu: f64, density: f64) -> Result<Self, FemError> {
        Self::build(SolidKind::Wedge6, &nodes, E, nu, density)
    }

    /// 4-node tetrahedron with positive-volume node ordering
    /// (`0,1,2` CCW seen from node `3`).
    ///
    /// # Errors
    ///
    /// As [`hex8`](Self::hex8).
    #[allow(non_snake_case)]
    pub fn tet4(nodes: [usize; 4], E: f64, nu: f64, density: f64) -> Result<Self, FemError> {
        Self::build(SolidKind::Tet4, &nodes, E, nu, density)
    }

    /// 10-node quadratic tetrahedron: corners as [`tet4`](Self::tet4),
    /// then mid-edge nodes `4:(0,1) 5:(1,2) 6:(2,0) 7:(0,3) 8:(1,3)
    /// 9:(2,3)`.
    ///
    /// # Errors
    ///
    /// As [`hex8`](Self::hex8).
    #[allow(non_snake_case)]
    pub fn tet10(nodes: [usize; 10], E: f64, nu: f64, density: f64) -> Result<Self, FemError> {
        Self::build(SolidKind::Tet10, &nodes, E, nu, density)
    }

    /// Set the stiffness integration rule (only affects Hex8; reduced
    /// integration adds hourglass stabilization, see module docs).
    pub fn with_integration(mut self, integration: SolidIntegration) -> Self {
        self.integration = integration;
        self
    }

    /// Set the hourglass stabilization factor for reduced-integration
    /// Hex8.  The stabilization stiffness is
    /// `κ = factor · E · V / Σ|xᵢ − x̄|²` per hourglass mode (mode
    /// `ξηζ` weighted `2/3`), orthogonalized against rigid and
    /// constant-strain fields.  Default [`DEFAULT_HOURGLASS_FACTOR`]
    /// (bending-matched for a cube).  `0` disables stabilization, leaving
    /// 12 zero-energy modes — the model will usually be singular.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for a negative or non-finite factor.
    pub fn with_hourglass_factor(mut self, factor: f64) -> Result<Self, FemError> {
        if !(factor.is_finite() && factor >= 0.0) {
            return Err(FemError::InvalidInput(format!(
                "hourglass factor must be finite and ≥ 0, got {factor}"
            )));
        }
        self.hourglass_factor = factor;
        Ok(self)
    }

    /// Node indices.
    pub fn nodes(&self) -> &[usize] {
        &self.nodes[..self.kind.n_nodes()]
    }
    /// Element kind.
    pub fn kind(&self) -> SolidKind {
        self.kind
    }
    /// Elastic modulus.
    #[allow(non_snake_case)]
    pub fn E(&self) -> f64 {
        self.e
    }
    /// Poisson ratio.
    pub fn nu(&self) -> f64 {
        self.nu
    }
    /// Shear modulus `E / (2(1+ν))`.
    #[allow(non_snake_case)]
    pub fn G(&self) -> f64 {
        self.e / (2.0 * (1.0 + self.nu))
    }
    /// Mass density (mass / volume).
    pub fn density(&self) -> f64 {
        self.density
    }
    /// Stiffness integration rule.
    pub fn integration(&self) -> SolidIntegration {
        self.integration
    }
    /// Hourglass stabilization factor (reduced Hex8 only).
    pub fn hourglass_factor(&self) -> f64 {
        self.hourglass_factor
    }
    /// Face node lists (local indices; see [`SolidKind::faces`]).
    pub fn faces(&self) -> &'static [&'static [usize]] {
        self.kind.faces()
    }

    /// Local node indices of face `face`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-range face.
    pub fn face_nodes(&self, face: usize) -> Result<&'static [usize], FemError> {
        self.kind.faces().get(face).copied().ok_or_else(|| {
            FemError::InvalidInput(format!(
                "{:?} face {face} out of bounds ({} faces)",
                self.kind,
                self.kind.n_faces()
            ))
        })
    }

    fn check_coords(&self, coords: &[[f64; 3]]) -> Result<(), FemError> {
        if coords.len() != self.kind.n_nodes() {
            return Err(FemError::InvalidInput(format!(
                "{:?} element needs {} node coordinates, got {}",
                self.kind,
                self.kind.n_nodes(),
                coords.len()
            )));
        }
        if coords.iter().flatten().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "solid node coordinates must be finite".into(),
            ));
        }
        Ok(())
    }

    /// Validate the geometry (positive Jacobian determinant at every full
    /// quadrature point and at the centre) and return the volume.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for a degenerate / inverted element
    /// (wrong node ordering, collapsed or self-intersecting shape).
    pub fn validate_geometry(&self, coords: &[[f64; 3]]) -> Result<f64, FemError> {
        self.check_coords(coords)?;
        let mut volume = 0.0;
        for gp in full_quadrature(self.kind) {
            let det = jacobian(self.kind, coords, gp.nat).1;
            if !(det.is_finite() && det > 0.0) {
                return Err(FemError::InvalidModel(format!(
                    "{:?} element has non-positive Jacobian determinant {det:.3e} \
                     (degenerate or inverted node ordering)",
                    self.kind
                )));
            }
            volume += gp.w * det;
        }
        let det_c = jacobian(self.kind, coords, centre_nat(self.kind)).1;
        if !(det_c.is_finite() && det_c > 0.0) {
            return Err(FemError::InvalidModel(format!(
                "{:?} element has non-positive Jacobian determinant {det_c:.3e} at its centre",
                self.kind
            )));
        }
        Ok(volume)
    }

    /// Element volume (full quadrature).
    ///
    /// # Errors
    ///
    /// As [`validate_geometry`](Self::validate_geometry).
    pub fn volume(&self, coords: &[[f64; 3]]) -> Result<f64, FemError> {
        self.validate_geometry(coords)
    }

    /// Volume centroid (global coordinates).
    ///
    /// # Errors
    ///
    /// As [`validate_geometry`](Self::validate_geometry).
    pub fn centroid(&self, coords: &[[f64; 3]]) -> Result<[f64; 3], FemError> {
        let volume = self.validate_geometry(coords)?;
        let mut c = [0.0; 3];
        for gp in full_quadrature(self.kind) {
            let (n, _) = shape(self.kind, gp.nat);
            let det = jacobian(self.kind, coords, gp.nat).1;
            for (i, &ni) in n.iter().enumerate() {
                for a in 0..3 {
                    c[a] += gp.w * det * ni * coords[i][a];
                }
            }
        }
        Ok([c[0] / volume, c[1] / volume, c[2] / volume])
    }

    /// Characteristic length `V^(1/3)`.
    ///
    /// # Errors
    ///
    /// As [`validate_geometry`](Self::validate_geometry).
    pub fn characteristic_length(&self, coords: &[[f64; 3]]) -> Result<f64, FemError> {
        Ok(self.volume(coords)?.cbrt())
    }

    /// Rotational penalty diagonal for a solid-only node of this element:
    /// [`ROTATIONAL_PENALTY_FACTOR`] `· E · V` (since `L³ = V`).
    ///
    /// # Errors
    ///
    /// As [`validate_geometry`](Self::validate_geometry).
    pub fn rotational_penalty(&self, coords: &[[f64; 3]]) -> Result<f64, FemError> {
        Ok(ROTATIONAL_PENALTY_FACTOR * self.e * self.volume(coords)?)
    }

    /// Isotropic constitutive matrix `D` (6×6, engineering shear strains,
    /// order `[xx, yy, zz, xy, yz, zx]`).
    pub fn constitutive(&self) -> [[f64; 6]; 6] {
        let lam = self.e * self.nu / ((1.0 + self.nu) * (1.0 - 2.0 * self.nu));
        let mu = self.G();
        let mut d = [[0.0; 6]; 6];
        for a in 0..3 {
            for v in d[a].iter_mut().take(3) {
                *v = lam;
            }
            d[a][a] = lam + 2.0 * mu;
            d[3 + a][3 + a] = mu;
        }
        d
    }
}

// ---------------------------------------------------------------------------
// Shape functions, Jacobian, quadrature
// ---------------------------------------------------------------------------

/// Hex8 node signs `(ξ, η, ζ)` in node order.
const HEX_SIGNS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

/// Tet10 mid-edge node corner pairs (nodes 4..10).
const TET10_EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];

/// Natural coordinates of the centre.
fn centre_nat(kind: SolidKind) -> [f64; 3] {
    match kind {
        SolidKind::Hex8 => [0.0, 0.0, 0.0],
        SolidKind::Wedge6 => [1.0 / 3.0, 1.0 / 3.0, 0.0],
        SolidKind::Tet4 | SolidKind::Tet10 => [0.25, 0.25, 0.25],
    }
}

/// Natural coordinates of node `i`.
fn node_nat(kind: SolidKind, i: usize) -> [f64; 3] {
    match kind {
        SolidKind::Hex8 => HEX_SIGNS[i],
        SolidKind::Wedge6 => {
            let tri = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]][i % 3];
            [tri[0], tri[1], if i < 3 { -1.0 } else { 1.0 }]
        }
        SolidKind::Tet4 | SolidKind::Tet10 => {
            let corner = [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ];
            if i < 4 {
                corner[i]
            } else {
                let (a, b) = TET10_EDGES[i - 4];
                [
                    0.5 * (corner[a][0] + corner[b][0]),
                    0.5 * (corner[a][1] + corner[b][1]),
                    0.5 * (corner[a][2] + corner[b][2]),
                ]
            }
        }
    }
}

/// Shape functions and natural derivatives `dN/d(ξ,η,ζ)` at `nat`.
fn shape(kind: SolidKind, nat: [f64; 3]) -> (Vec<f64>, Vec<[f64; 3]>) {
    match kind {
        SolidKind::Hex8 => {
            let mut n = vec![0.0; 8];
            let mut dn = vec![[0.0; 3]; 8];
            for i in 0..8 {
                let s = HEX_SIGNS[i];
                let f = [
                    1.0 + s[0] * nat[0],
                    1.0 + s[1] * nat[1],
                    1.0 + s[2] * nat[2],
                ];
                n[i] = 0.125 * f[0] * f[1] * f[2];
                dn[i] = [
                    0.125 * s[0] * f[1] * f[2],
                    0.125 * f[0] * s[1] * f[2],
                    0.125 * f[0] * f[1] * s[2],
                ];
            }
            (n, dn)
        }
        SolidKind::Wedge6 => {
            // Triangle barycentric L in (r, s), prism axis t ∈ [-1, 1].
            let l = [1.0 - nat[0] - nat[1], nat[0], nat[1]];
            let dl = [[-1.0, -1.0], [1.0, 0.0], [0.0, 1.0]];
            let mut n = vec![0.0; 6];
            let mut dn = vec![[0.0; 3]; 6];
            for i in 0..3 {
                for (half, sgn) in [(0.5 * (1.0 - nat[2]), -0.5), (0.5 * (1.0 + nat[2]), 0.5)] {
                    let idx = if sgn < 0.0 { i } else { i + 3 };
                    n[idx] = l[i] * half;
                    dn[idx] = [dl[i][0] * half, dl[i][1] * half, l[i] * sgn];
                }
            }
            (n, dn)
        }
        SolidKind::Tet4 | SolidKind::Tet10 => {
            // Barycentric L in (r, s, t).
            let l = [1.0 - nat[0] - nat[1] - nat[2], nat[0], nat[1], nat[2]];
            let dl = [
                [-1.0, -1.0, -1.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ];
            if kind == SolidKind::Tet4 {
                return (l.to_vec(), dl.to_vec());
            }
            let mut n = vec![0.0; 10];
            let mut dn = vec![[0.0; 3]; 10];
            for i in 0..4 {
                n[i] = l[i] * (2.0 * l[i] - 1.0);
                for a in 0..3 {
                    dn[i][a] = (4.0 * l[i] - 1.0) * dl[i][a];
                }
            }
            for (m, &(i, j)) in TET10_EDGES.iter().enumerate() {
                n[4 + m] = 4.0 * l[i] * l[j];
                for a in 0..3 {
                    dn[4 + m][a] = 4.0 * (dl[i][a] * l[j] + l[i] * dl[j][a]);
                }
            }
            (n, dn)
        }
    }
}

/// Jacobian `J[a][b] = ∂x_a/∂ξ_b` and its determinant at `nat`.
fn jacobian(kind: SolidKind, coords: &[[f64; 3]], nat: [f64; 3]) -> ([[f64; 3]; 3], f64) {
    let (_, dn) = shape(kind, nat);
    let mut j = [[0.0; 3]; 3];
    for (i, d) in dn.iter().enumerate() {
        for a in 0..3 {
            for b in 0..3 {
                j[a][b] += d[b] * coords[i][a];
            }
        }
    }
    let det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
        - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
    (j, det)
}

/// Cartesian shape-function gradients `∇Nᵢ` at `nat`; errors when the
/// Jacobian is singular / inverted there.
fn gradients(
    kind: SolidKind,
    coords: &[[f64; 3]],
    nat: [f64; 3],
) -> Result<(Vec<[f64; 3]>, f64), FemError> {
    let (_, dn) = shape(kind, nat);
    let (j, det) = jacobian(kind, coords, nat);
    if !(det.is_finite() && det > 0.0) {
        return Err(FemError::InvalidModel(format!(
            "{kind:?} element has non-positive Jacobian determinant {det:.3e} \
             (degenerate or inverted node ordering)"
        )));
    }
    // J^{-1} via cofactors; ∇x N = J^{-T} ∇ξ N.
    let inv = [
        [
            (j[1][1] * j[2][2] - j[1][2] * j[2][1]) / det,
            (j[0][2] * j[2][1] - j[0][1] * j[2][2]) / det,
            (j[0][1] * j[1][2] - j[0][2] * j[1][1]) / det,
        ],
        [
            (j[1][2] * j[2][0] - j[1][0] * j[2][2]) / det,
            (j[0][0] * j[2][2] - j[0][2] * j[2][0]) / det,
            (j[0][2] * j[1][0] - j[0][0] * j[1][2]) / det,
        ],
        [
            (j[1][0] * j[2][1] - j[1][1] * j[2][0]) / det,
            (j[0][1] * j[2][0] - j[0][0] * j[2][1]) / det,
            (j[0][0] * j[1][1] - j[0][1] * j[1][0]) / det,
        ],
    ];
    let grads = dn
        .iter()
        .map(|d| {
            [
                inv[0][0] * d[0] + inv[1][0] * d[1] + inv[2][0] * d[2],
                inv[0][1] * d[0] + inv[1][1] * d[1] + inv[2][1] * d[2],
                inv[0][2] * d[0] + inv[1][2] * d[1] + inv[2][2] * d[2],
            ]
        })
        .collect();
    Ok((grads, det))
}

struct GaussPt {
    nat: [f64; 3],
    w: f64,
}

/// Full quadrature rule of a kind (also used for loads / mass / volume).
fn full_quadrature(kind: SolidKind) -> Vec<GaussPt> {
    match kind {
        SolidKind::Hex8 => {
            let g = 1.0 / 3.0f64.sqrt();
            let mut pts = Vec::with_capacity(8);
            for &xi in &[-g, g] {
                for &eta in &[-g, g] {
                    for &zeta in &[-g, g] {
                        pts.push(GaussPt {
                            nat: [xi, eta, zeta],
                            w: 1.0,
                        });
                    }
                }
            }
            pts
        }
        SolidKind::Wedge6 => {
            // 3-point triangle (weights sum to the reference area 1/2)
            // × 2-point Gauss in t.
            let tri = [
                (1.0 / 6.0, 1.0 / 6.0),
                (2.0 / 3.0, 1.0 / 6.0),
                (1.0 / 6.0, 2.0 / 3.0),
            ];
            let g = 1.0 / 3.0f64.sqrt();
            let mut pts = Vec::with_capacity(6);
            for &(r, s) in &tri {
                for &t in &[-g, g] {
                    pts.push(GaussPt {
                        nat: [r, s, t],
                        w: 1.0 / 6.0,
                    });
                }
            }
            pts
        }
        SolidKind::Tet4 => vec![GaussPt {
            nat: [0.25, 0.25, 0.25],
            w: 1.0 / 6.0,
        }],
        SolidKind::Tet10 => {
            // 4-point rule, barycentric (a, b, b, b) permutations.
            let (a, b) = (0.585_410_196_624_968_5, 0.138_196_601_125_010_5);
            let bary = [[a, b, b, b], [b, a, b, b], [b, b, a, b], [b, b, b, a]];
            bary.iter()
                .map(|l| GaussPt {
                    nat: [l[1], l[2], l[3]],
                    w: 1.0 / 24.0,
                })
                .collect()
        }
    }
}

/// Stiffness quadrature rule (reduced Hex8: single centre point).
fn stiffness_quadrature(kind: SolidKind, integration: SolidIntegration) -> Vec<GaussPt> {
    if kind == SolidKind::Hex8 && integration == SolidIntegration::Reduced {
        vec![GaussPt {
            nat: [0.0, 0.0, 0.0],
            w: 8.0,
        }]
    } else {
        full_quadrature(kind)
    }
}

// ---------------------------------------------------------------------------
// Stiffness, loads, mass, recovery
// ---------------------------------------------------------------------------

/// Strain-displacement matrix rows for one node gradient `(gx, gy, gz)`:
/// `Bᵢ` (6×3) with `ε = Σ Bᵢ uᵢ`, engineering shear strains.
fn b_block(g: [f64; 3]) -> [[f64; 3]; 6] {
    [
        [g[0], 0.0, 0.0],
        [0.0, g[1], 0.0],
        [0.0, 0.0, g[2]],
        [g[1], g[0], 0.0],
        [0.0, g[2], g[1]],
        [g[2], 0.0, g[0]],
    ]
}

/// Expand a `3n` translational matrix to `6n` (zero rotational rows/cols).
fn expand6(k3: &[Vec<f64>], n: usize) -> Vec<Vec<f64>> {
    let mut k = vec![vec![0.0; 6 * n]; 6 * n];
    for i in 0..n {
        for a in 0..3 {
            for j in 0..n {
                for b in 0..3 {
                    k[6 * i + a][6 * j + b] = k3[3 * i + a][3 * j + b];
                }
            }
        }
    }
    k
}

/// Expand a `3n` translational vector to `6n` (zero rotational entries).
fn expand6_vec(f3: &[f64], n: usize) -> Vec<f64> {
    let mut f = vec![0.0; 6 * n];
    for i in 0..n {
        f[6 * i..6 * i + 3].copy_from_slice(&f3[3 * i..3 * i + 3]);
    }
    f
}

impl SolidElement3D {
    /// Element stiffness in translational DOFs (`3n × 3n`, node-major
    /// `[ux, uy, uz]` per node, global axes):
    /// `K = ∫ Bᵀ D B dV` (+ hourglass stabilization for reduced Hex8).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for degenerate / inverted geometry.
    pub fn stiffness(&self, coords: &[[f64; 3]]) -> Result<Vec<Vec<f64>>, FemError> {
        self.check_coords(coords)?;
        let n = self.kind.n_nodes();
        let nd = 3 * n;
        let d = self.constitutive();
        let mut k = vec![vec![0.0; nd]; nd];
        for gp in stiffness_quadrature(self.kind, self.integration) {
            let (grads, det) = gradients(self.kind, coords, gp.nat)?;
            // B (6 × nd) and DB.
            let mut b = vec![vec![0.0; nd]; 6];
            for (i, &g) in grads.iter().enumerate() {
                let bi = b_block(g);
                for r in 0..6 {
                    b[r][3 * i..3 * i + 3].copy_from_slice(&bi[r]);
                }
            }
            let mut db = vec![vec![0.0; nd]; 6];
            for r in 0..6 {
                for c in 0..nd {
                    db[r][c] = (0..6).map(|s| d[r][s] * b[s][c]).sum();
                }
            }
            let w = gp.w * det;
            for a in 0..nd {
                for c in 0..nd {
                    k[a][c] += w * (0..6).map(|r| b[r][a] * db[r][c]).sum::<f64>();
                }
            }
        }
        if self.kind == SolidKind::Hex8
            && self.integration == SolidIntegration::Reduced
            && self.hourglass_factor > 0.0
        {
            self.add_hourglass(coords, &mut k)?;
        }
        // Exact symmetry (quadrature round-off only).
        for a in 0..nd {
            for c in a + 1..nd {
                let v = 0.5 * (k[a][c] + k[c][a]);
                k[a][c] = v;
                k[c][a] = v;
            }
        }
        Ok(k)
    }

    /// Flanagan–Belytschko hourglass stabilization for the 1-point Hex8:
    /// modes `ξη, ηζ, ζξ, ξηζ` orthogonalized against rigid and
    /// constant-strain fields, `K += Σ_α κ_α (γ_α γ_αᵀ) ⊗ I₃`.
    fn add_hourglass(&self, coords: &[[f64; 3]], k: &mut [Vec<f64>]) -> Result<(), FemError> {
        let volume = self.volume(coords)?;
        let (grads, _) = gradients(self.kind, coords, [0.0, 0.0, 0.0])?;
        let mut xbar = [0.0; 3];
        for p in coords {
            for a in 0..3 {
                xbar[a] += p[a] / 8.0;
            }
        }
        let spread: f64 = coords
            .iter()
            .map(|p| (0..3).map(|a| (p[a] - xbar[a]).powi(2)).sum::<f64>())
            .sum();
        if !(spread.is_finite() && spread > 0.0) {
            return Err(FemError::InvalidModel(
                "Hex8 element nodes are coincident".into(),
            ));
        }
        let kappa = self.hourglass_factor * self.e * volume / spread;
        let modes: [([f64; 8], f64); 4] = {
            let mut h = [[0.0; 8]; 4];
            for i in 0..8 {
                let s = HEX_SIGNS[i];
                h[0][i] = s[0] * s[1];
                h[1][i] = s[1] * s[2];
                h[2][i] = s[2] * s[0];
                h[3][i] = s[0] * s[1] * s[2];
            }
            [(h[0], 1.0), (h[1], 1.0), (h[2], 1.0), (h[3], 2.0 / 3.0)]
        };
        for (h, weight) in modes {
            // γᵢ = hᵢ − (Σⱼ hⱼxⱼ)·∇Nᵢ(0): orthogonal to translations
            // (Σγ = 0) and linear fields (Σγᵢxᵢ = 0).
            let mut hx = [0.0; 3];
            for j in 0..8 {
                for a in 0..3 {
                    hx[a] += h[j] * coords[j][a];
                }
            }
            let gamma: Vec<f64> = (0..8)
                .map(|i| h[i] - (0..3).map(|a| hx[a] * grads[i][a]).sum::<f64>())
                .collect();
            let c = weight * kappa;
            for i in 0..8 {
                for j in 0..8 {
                    let v = c * gamma[i] * gamma[j];
                    for a in 0..3 {
                        k[3 * i + a][3 * j + a] += v;
                    }
                }
            }
        }
        Ok(())
    }

    /// Element stiffness expanded to the model's 6 DOFs per node
    /// (`6n × 6n`, rotational rows/columns zero), global axes.
    ///
    /// # Errors
    ///
    /// As [`stiffness`](Self::stiffness).
    pub fn global_stiffness(&self, coords: &[[f64; 3]]) -> Result<Vec<Vec<f64>>, FemError> {
        Ok(expand6(&self.stiffness(coords)?, self.kind.n_nodes()))
    }

    /// Consistent nodal loads (`6n`, rotational entries zero) of a uniform
    /// face pressure `p` — **positive `p` acts inward** (traction
    /// `−p·n`, `n` the outward normal).  Integrated with face quadrature
    /// over the isoparametric face, so the resultant is exactly
    /// `−p·A·n̄` for a planar face.
    ///
    /// # Errors
    ///
    /// Out-of-range face, non-finite `p`, or degenerate geometry.
    pub fn face_pressure_loads(
        &self,
        coords: &[[f64; 3]],
        face: usize,
        p: f64,
    ) -> Result<Vec<f64>, FemError> {
        self.check_coords(coords)?;
        if !p.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "face pressure must be finite, got {p}"
            )));
        }
        let face_nodes = self.face_nodes(face)?;
        self.validate_geometry(coords)?;
        let n = self.kind.n_nodes();
        let mut f3 = vec![0.0; 3 * n];
        for (uv, w) in face_quadrature(face_nodes.len()) {
            let (fn_, dfn) = face_shape(face_nodes.len(), uv);
            // Tangents dx/du, dx/dv; cross product = n·dA/(du dv).
            let mut tang = [[0.0; 3]; 2];
            for (fi, &node) in face_nodes.iter().enumerate() {
                for a in 0..3 {
                    tang[0][a] += dfn[fi][0] * coords[node][a];
                    tang[1][a] += dfn[fi][1] * coords[node][a];
                }
            }
            let cross = [
                tang[0][1] * tang[1][2] - tang[0][2] * tang[1][1],
                tang[0][2] * tang[1][0] - tang[0][0] * tang[1][2],
                tang[0][0] * tang[1][1] - tang[0][1] * tang[1][0],
            ];
            // t·dA = −p·n·dA = −p·cross·du·dv (node order ⇒ outward).
            for (fi, &node) in face_nodes.iter().enumerate() {
                for a in 0..3 {
                    f3[3 * node + a] += -p * w * fn_[fi] * cross[a];
                }
            }
        }
        Ok(expand6_vec(&f3, n))
    }

    /// Area of face `face` (isoparametric face quadrature).
    ///
    /// # Errors
    ///
    /// Out-of-range face or degenerate geometry.
    pub fn face_area(&self, coords: &[[f64; 3]], face: usize) -> Result<f64, FemError> {
        self.check_coords(coords)?;
        let face_nodes = self.face_nodes(face)?;
        let mut area = 0.0;
        for (uv, w) in face_quadrature(face_nodes.len()) {
            let (_, dfn) = face_shape(face_nodes.len(), uv);
            let mut tang = [[0.0; 3]; 2];
            for (fi, &node) in face_nodes.iter().enumerate() {
                for a in 0..3 {
                    tang[0][a] += dfn[fi][0] * coords[node][a];
                    tang[1][a] += dfn[fi][1] * coords[node][a];
                }
            }
            let cross = [
                tang[0][1] * tang[1][2] - tang[0][2] * tang[1][1],
                tang[0][2] * tang[1][0] - tang[0][0] * tang[1][2],
                tang[0][0] * tang[1][1] - tang[0][1] * tang[1][0],
            ];
            area += w * cross.iter().map(|v| v * v).sum::<f64>().sqrt();
        }
        Ok(area)
    }

    /// Consistent nodal loads (`6n`) of a uniform body force `b`
    /// (force / volume, global axes): `fᵢ = ∫ Nᵢ b dV` (full quadrature).
    ///
    /// # Errors
    ///
    /// Non-finite `b` or degenerate geometry.
    pub fn body_force_loads(&self, coords: &[[f64; 3]], b: [f64; 3]) -> Result<Vec<f64>, FemError> {
        self.check_coords(coords)?;
        if b.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "body force vector must be finite".into(),
            ));
        }
        let n = self.kind.n_nodes();
        let mut f3 = vec![0.0; 3 * n];
        for gp in full_quadrature(self.kind) {
            let (shape_n, _) = shape(self.kind, gp.nat);
            let det = jacobian(self.kind, coords, gp.nat).1;
            if !(det.is_finite() && det > 0.0) {
                return Err(FemError::InvalidModel(format!(
                    "{:?} element has non-positive Jacobian determinant {det:.3e}",
                    self.kind
                )));
            }
            for i in 0..n {
                for a in 0..3 {
                    f3[3 * i + a] += gp.w * det * shape_n[i] * b[a];
                }
            }
        }
        Ok(expand6_vec(&f3, n))
    }

    /// Consistent nodal loads (`6n`) of self-weight `ρ·g` (`g` gravity
    /// acceleration, global axes).
    ///
    /// # Errors
    ///
    /// Non-finite `g` or degenerate geometry.
    pub fn self_weight_loads(
        &self,
        coords: &[[f64; 3]],
        gravity: [f64; 3],
    ) -> Result<Vec<f64>, FemError> {
        if gravity.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "gravity vector must be finite".into(),
            ));
        }
        self.body_force_loads(
            coords,
            [
                self.density * gravity[0],
                self.density * gravity[1],
                self.density * gravity[2],
            ],
        )
    }

    /// Mass matrix expanded to 6 DOFs per node (`6n × 6n`, rotational
    /// rows/columns zero): consistent `ρ∫NᵢNⱼ dV ⊗ I₃` (full quadrature)
    /// or lumped equal shares `ρV/n` per node (see module docs).
    ///
    /// # Errors
    ///
    /// Degenerate geometry.
    pub fn mass_matrix(
        &self,
        coords: &[[f64; 3]],
        consistent: bool,
    ) -> Result<Vec<Vec<f64>>, FemError> {
        let volume = self.validate_geometry(coords)?;
        let n = self.kind.n_nodes();
        let mut m3 = vec![vec![0.0; 3 * n]; 3 * n];
        if consistent {
            for gp in full_quadrature(self.kind) {
                let (shape_n, _) = shape(self.kind, gp.nat);
                let det = jacobian(self.kind, coords, gp.nat).1;
                for i in 0..n {
                    for j in 0..n {
                        let v = self.density * gp.w * det * shape_n[i] * shape_n[j];
                        for a in 0..3 {
                            m3[3 * i + a][3 * j + a] += v;
                        }
                    }
                }
            }
        } else {
            let share = self.density * volume / n as f64;
            for i in 0..n {
                for a in 0..3 {
                    m3[3 * i + a][3 * i + a] = share;
                }
            }
        }
        Ok(expand6(&m3, n))
    }

    /// Stress/strain at natural coordinates `nat` for translational nodal
    /// displacements `u` (`3n`, global axes).
    ///
    /// # Errors
    ///
    /// Wrong `u` length or degenerate geometry at `nat`.
    pub fn stress_at(
        &self,
        coords: &[[f64; 3]],
        u: &[f64],
        nat: [f64; 3],
    ) -> Result<SolidPointResult, FemError> {
        self.check_coords(coords)?;
        let n = self.kind.n_nodes();
        if u.len() != 3 * n {
            return Err(FemError::InvalidInput(format!(
                "solid displacement vector has {} entries, expected {}",
                u.len(),
                3 * n
            )));
        }
        let (grads, _) = gradients(self.kind, coords, nat)?;
        let mut strain = [0.0; 6];
        for (i, &g) in grads.iter().enumerate() {
            let bi = b_block(g);
            for r in 0..6 {
                strain[r] +=
                    bi[r][0] * u[3 * i] + bi[r][1] * u[3 * i + 1] + bi[r][2] * u[3 * i + 2];
            }
        }
        let d = self.constitutive();
        let mut stress = [0.0; 6];
        for r in 0..6 {
            stress[r] = (0..6).map(|c| d[r][c] * strain[c]).sum();
        }
        Ok(SolidPointResult::from_stress_strain(stress, strain))
    }

    /// Recover centroid and nodal results from the element's `6n`
    /// displacement vector (global axes; rotational entries ignored).
    /// Results are linear in `u`, so this also gives exact results of
    /// linear load combinations (not of SRSS/CQC envelopes).
    ///
    /// # Errors
    ///
    /// Wrong vector length or degenerate geometry.
    pub fn recover(&self, coords: &[[f64; 3]], u: &[f64]) -> Result<SolidResult, FemError> {
        let n = self.kind.n_nodes();
        if u.len() != 6 * n {
            return Err(FemError::InvalidInput(format!(
                "solid displacement vector has {} entries, expected {}",
                u.len(),
                6 * n
            )));
        }
        let volume = self.validate_geometry(coords)?;
        let centroid = self.centroid(coords)?;
        let u3: Vec<f64> = (0..n)
            .flat_map(|i| u[6 * i..6 * i + 3].iter().copied())
            .collect();
        let at_centroid = self.stress_at(coords, &u3, centre_nat(self.kind))?;
        let at_nodes =
            if self.kind == SolidKind::Hex8 && self.integration == SolidIntegration::Reduced {
                vec![at_centroid; n]
            } else if self.kind == SolidKind::Hex8 {
                // Extrapolate the 2×2×2 Gauss values to the nodes (tensor
                // product of the 1-D linear extrapolation from ±1/√3 to ±1).
                let g = 1.0 / 3.0f64.sqrt();
                let mut gp_pts = Vec::with_capacity(8);
                for &xi in &[-g, g] {
                    for &eta in &[-g, g] {
                        for &zeta in &[-g, g] {
                            gp_pts.push((
                                [xi, eta, zeta],
                                self.stress_at(coords, &u3, [xi, eta, zeta])?,
                            ));
                        }
                    }
                }
                let (hi, lo) = (0.5 * (1.0 + 3.0f64.sqrt()), -0.5 * (3.0f64.sqrt() - 1.0));
                (0..n)
                    .map(|i| {
                        let s = HEX_SIGNS[i];
                        let mut stress = [0.0; 6];
                        let mut strain = [0.0; 6];
                        for (nat, pt) in &gp_pts {
                            let mut w = 1.0;
                            for a in 0..3 {
                                w *= if nat[a].signum() == s[a] { hi } else { lo };
                            }
                            for r in 0..6 {
                                stress[r] += w * pt.stress[r];
                                strain[r] += w * pt.strain[r];
                            }
                        }
                        SolidPointResult::from_stress_strain(stress, strain)
                    })
                    .collect()
            } else {
                (0..n)
                    .map(|i| self.stress_at(coords, &u3, node_nat(self.kind, i)))
                    .collect::<Result<Vec<_>, _>>()?
            };
        Ok(SolidResult {
            nodes: self.nodes().to_vec(),
            kind: Some(self.kind),
            centroid,
            volume,
            at_centroid,
            at_nodes,
        })
    }
}

// ---------------------------------------------------------------------------
// Face shape functions and quadrature
// ---------------------------------------------------------------------------

/// Face quadrature points `(u, v)` and weights for a face with `m` nodes
/// (4: bilinear quad, 3: linear triangle, 6: quadratic triangle).
fn face_quadrature(m: usize) -> Vec<([f64; 2], f64)> {
    match m {
        4 => {
            let g = 1.0 / 3.0f64.sqrt();
            let mut pts = Vec::with_capacity(4);
            for &u in &[-g, g] {
                for &v in &[-g, g] {
                    pts.push(([u, v], 1.0));
                }
            }
            pts
        }
        _ => vec![
            ([1.0 / 6.0, 1.0 / 6.0], 1.0 / 6.0),
            ([2.0 / 3.0, 1.0 / 6.0], 1.0 / 6.0),
            ([1.0 / 6.0, 2.0 / 3.0], 1.0 / 6.0),
        ],
    }
}

/// Face shape functions and derivatives `dN/d(u, v)` at `(u, v)`.
/// Node order matches the face lists: quad corners CCW; triangle corners
/// then (for `m = 6`) mid-edge nodes of `c₀c₁, c₁c₂, c₂c₀`.
fn face_shape(m: usize, uv: [f64; 2]) -> (Vec<f64>, Vec<[f64; 2]>) {
    if m == 4 {
        let signs = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let mut n = vec![0.0; 4];
        let mut dn = vec![[0.0; 2]; 4];
        for i in 0..4 {
            let s = signs[i];
            n[i] = 0.25 * (1.0 + s[0] * uv[0]) * (1.0 + s[1] * uv[1]);
            dn[i] = [
                0.25 * s[0] * (1.0 + s[1] * uv[1]),
                0.25 * (1.0 + s[0] * uv[0]) * s[1],
            ];
        }
        return (n, dn);
    }
    let l = [1.0 - uv[0] - uv[1], uv[0], uv[1]];
    let dl = [[-1.0, -1.0], [1.0, 0.0], [0.0, 1.0]];
    if m == 3 {
        return (l.to_vec(), dl.to_vec());
    }
    let mut n = vec![0.0; 6];
    let mut dn = vec![[0.0; 2]; 6];
    for i in 0..3 {
        n[i] = l[i] * (2.0 * l[i] - 1.0);
        dn[i] = [(4.0 * l[i] - 1.0) * dl[i][0], (4.0 * l[i] - 1.0) * dl[i][1]];
    }
    for (k, (i, j)) in [(0usize, 1usize), (1, 2), (2, 0)].iter().enumerate() {
        n[3 + k] = 4.0 * l[*i] * l[*j];
        dn[3 + k] = [
            4.0 * (dl[*i][0] * l[*j] + l[*i] * dl[*j][0]),
            4.0 * (dl[*i][1] * l[*j] + l[*i] * dl[*j][1]),
        ];
    }
    (n, dn)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    const E: f64 = 2.0e11;
    const NU: f64 = 0.3;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol * (1.0 + b.abs())
    }

    /// Distorted element of each kind (node coords in element order).
    fn sample(kind: SolidKind) -> (SolidElement3D, Vec<[f64; 3]>) {
        match kind {
            SolidKind::Hex8 => (
                SolidElement3D::hex8([0, 1, 2, 3, 4, 5, 6, 7], E, NU, 7850.0).unwrap(),
                vec![
                    [0.0, 0.0, 0.0],
                    [1.1, 0.05, -0.02],
                    [1.0, 0.95, 0.03],
                    [-0.05, 1.05, 0.0],
                    [0.02, -0.03, 1.2],
                    [1.05, 0.0, 1.15],
                    [0.95, 1.0, 1.25],
                    [0.0, 1.0, 1.1],
                ],
            ),
            SolidKind::Wedge6 => (
                SolidElement3D::wedge6([0, 1, 2, 3, 4, 5], E, NU, 7850.0).unwrap(),
                vec![
                    [0.0, 0.0, 0.0],
                    [2.0, 0.1, 0.05],
                    [0.2, 1.5, -0.03],
                    [0.1, 0.05, 1.2],
                    [1.9, 0.2, 1.15],
                    [0.3, 1.45, 1.25],
                ],
            ),
            SolidKind::Tet4 => (
                SolidElement3D::tet4([0, 1, 2, 3], E, NU, 7850.0).unwrap(),
                vec![
                    [0.0, 0.0, 0.0],
                    [1.2, 0.1, 0.0],
                    [0.1, 1.1, 0.2],
                    [0.2, 0.3, 1.3],
                ],
            ),
            SolidKind::Tet10 => {
                let c = [
                    [0.0, 0.0, 0.0],
                    [1.2, 0.1, 0.0],
                    [0.1, 1.1, 0.2],
                    [0.2, 0.3, 1.3],
                ];
                let mut coords = c.to_vec();
                for (a, b) in TET10_EDGES {
                    coords.push([
                        0.5 * (c[a][0] + c[b][0]),
                        0.5 * (c[a][1] + c[b][1]),
                        0.5 * (c[a][2] + c[b][2]),
                    ]);
                }
                (
                    SolidElement3D::tet10([0, 1, 2, 3, 4, 5, 6, 7, 8, 9], E, NU, 7850.0).unwrap(),
                    coords,
                )
            }
        }
    }

    const KINDS: [SolidKind; 4] = [
        SolidKind::Hex8,
        SolidKind::Wedge6,
        SolidKind::Tet4,
        SolidKind::Tet10,
    ];

    #[test]
    fn constructor_validation() {
        assert!(SolidElement3D::hex8([0, 1, 2, 3, 4, 5, 6, 6], E, NU, 0.0).is_err());
        assert!(SolidElement3D::hex8([0, 1, 2, 3, 4, 5, 6, 7], -E, NU, 0.0).is_err());
        assert!(SolidElement3D::tet4([0, 1, 2, 3], E, 0.5, 0.0).is_err());
        assert!(SolidElement3D::tet4([0, 1, 2, 3], E, -1.0, 0.0).is_err());
        assert!(SolidElement3D::tet4([0, 1, 2, 3], E, -0.5, -1.0).is_err());
        assert!(SolidElement3D::wedge6([0, 1, 2, 3, 4, 5], E, -0.5, 0.0).is_ok());
        let el = SolidElement3D::hex8([0, 1, 2, 3, 4, 5, 6, 7], E, NU, 0.0).unwrap();
        assert!(el.clone().with_hourglass_factor(-0.1).is_err());
        assert!(el.face_nodes(6).is_err());
    }

    #[test]
    fn volumes_and_centroids() {
        // Unit cube / unit prism / unit tet.
        let hex = SolidElement3D::hex8([0, 1, 2, 3, 4, 5, 6, 7], E, NU, 0.0).unwrap();
        let cube: Vec<[f64; 3]> = HEX_SIGNS
            .iter()
            .map(|s| [0.5 * (s[0] + 1.0), 0.5 * (s[1] + 1.0), 0.5 * (s[2] + 1.0)])
            .collect();
        assert!(close(hex.volume(&cube).unwrap(), 1.0, 1e-12));
        assert!(
            hex.centroid(&cube)
                .unwrap()
                .iter()
                .all(|&v| close(v, 0.5, 1e-12))
        );

        let wedge = SolidElement3D::wedge6([0, 1, 2, 3, 4, 5], E, NU, 0.0).unwrap();
        let prism = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 2.0],
            [1.0, 0.0, 2.0],
            [0.0, 1.0, 2.0],
        ];
        assert!(close(wedge.volume(&prism).unwrap(), 1.0, 1e-12));
        let c = wedge.centroid(&prism).unwrap();
        assert!(close(c[0], 1.0 / 3.0, 1e-12) && close(c[2], 1.0, 1e-12));

        let tet = SolidElement3D::tet4([0, 1, 2, 3], E, NU, 0.0).unwrap();
        let t = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        assert!(close(tet.volume(&t).unwrap(), 1.0 / 6.0, 1e-12));
        // Inverted ordering is rejected.
        let inv = vec![t[0], t[2], t[1], t[3]];
        assert!(tet.volume(&inv).is_err());
        assert!(tet.stiffness(&inv).is_err());
    }

    /// Constant-strain patch test on a distorted element of each kind:
    /// prescribed linear displacement must reproduce the exact constant
    /// stress at the centroid and at every node.
    #[test]
    fn patch_test_constant_strain() {
        // u = A·x + c; strain = [Axx, Ayy, Azz, Axy+Ayx, Ayz+Azy, Azx+Axz].
        let a = [
            [0.001, 0.0002, -0.0001],
            [0.0003, -0.0005, 0.0004],
            [0.0001, -0.0002, 0.0008],
        ];
        let strain = [
            a[0][0],
            a[1][1],
            a[2][2],
            a[0][1] + a[1][0],
            a[1][2] + a[2][1],
            a[2][0] + a[0][2],
        ];
        for kind in KINDS {
            for integration in [SolidIntegration::Full, SolidIntegration::Reduced] {
                let (el, coords) = sample(kind);
                let el = el.with_integration(integration);
                let d = el.constitutive();
                let mut expect = [0.0; 6];
                for r in 0..6 {
                    expect[r] = (0..6).map(|c| d[r][c] * strain[c]).sum();
                }
                let n = kind.n_nodes();
                let mut u6 = vec![0.0; 6 * n];
                for i in 0..n {
                    for r in 0..3 {
                        u6[6 * i + r] = (0..3).map(|c| a[r][c] * coords[i][c]).sum::<f64>()
                            + [0.01, -0.02, 0.03][r];
                    }
                }
                let res = el.recover(&coords, &u6).unwrap();
                let scale = expect.iter().map(|v| v.abs()).fold(0.0, f64::max);
                for pt in std::iter::once(&res.at_centroid).chain(res.at_nodes.iter()) {
                    for r in 0..6 {
                        assert!(
                            (pt.stress[r] - expect[r]).abs() <= 1e-9 * scale,
                            "{kind:?}/{integration:?} stress[{r}] {} vs {}",
                            pt.stress[r],
                            expect[r]
                        );
                        assert!((pt.strain[r] - strain[r]).abs() <= 1e-12);
                    }
                }
                // Internal forces balance (no resultant force / moment).
                let k = el.stiffness(&coords).unwrap();
                let u3: Vec<f64> = (0..n)
                    .flat_map(|i| u6[6 * i..6 * i + 3].iter().copied())
                    .collect();
                let mut resultant = [0.0; 3];
                let mut moment = [0.0; 3];
                for i in 0..n {
                    let f: Vec<f64> = (0..3)
                        .map(|r| (0..3 * n).map(|c| k[3 * i + r][c] * u3[c]).sum::<f64>())
                        .collect();
                    for r in 0..3 {
                        resultant[r] += f[r];
                    }
                    moment[0] += coords[i][1] * f[2] - coords[i][2] * f[1];
                    moment[1] += coords[i][2] * f[0] - coords[i][0] * f[2];
                    moment[2] += coords[i][0] * f[1] - coords[i][1] * f[0];
                }
                let scale = expect.iter().map(|v| v.abs()).fold(0.0, f64::max);
                assert!(resultant.iter().all(|&v| v.abs() < 1e-9 * scale));
                assert!(moment.iter().all(|&v| v.abs() < 1e-9 * scale));
            }
        }
    }

    #[test]
    fn rigid_body_modes_have_zero_energy() {
        // Translation + infinitesimal rotation: K·u = 0, also for the
        // stabilized reduced Hex8.
        let omega = [0.001, -0.002, 0.0015];
        for kind in KINDS {
            let (el, coords) = sample(kind);
            for el in [el.clone(), el.with_integration(SolidIntegration::Reduced)] {
                let n = kind.n_nodes();
                let mut u = vec![0.0; 3 * n];
                for i in 0..n {
                    let x = coords[i];
                    u[3 * i] = 0.01 + omega[1] * x[2] - omega[2] * x[1];
                    u[3 * i + 1] = -0.02 + omega[2] * x[0] - omega[0] * x[2];
                    u[3 * i + 2] = 0.03 + omega[0] * x[1] - omega[1] * x[0];
                }
                let k = el.stiffness(&coords).unwrap();
                let fmax = (0..3 * n)
                    .map(|r| (0..3 * n).map(|c| k[r][c] * u[c]).sum::<f64>().abs())
                    .fold(0.0, f64::max);
                assert!(fmax < 1e-6 * E * 0.001, "{kind:?} rigid force {fmax:e}");
            }
        }
    }

    #[test]
    fn hourglass_stabilization() {
        let (el, coords) = sample(SolidKind::Hex8);
        // Hourglass mode u_x = ξη at the nodes (zero strain at centre).
        let mut u = [0.0; 24];
        for i in 0..8 {
            u[3 * i] = HEX_SIGNS[i][0] * HEX_SIGNS[i][1];
        }
        let energy = |el: &SolidElement3D| {
            let k = el.stiffness(&coords).unwrap();
            0.5 * (0..24)
                .map(|r| u[r] * (0..24).map(|c| k[r][c] * u[c]).sum::<f64>())
                .sum::<f64>()
        };
        let bare = el
            .clone()
            .with_integration(SolidIntegration::Reduced)
            .with_hourglass_factor(0.0)
            .unwrap();
        let stabilized = el.with_integration(SolidIntegration::Reduced);
        assert!(
            energy(&bare).abs() < 1e-6 * E,
            "unstabilized hourglass energy"
        );
        assert!(
            energy(&stabilized) > 0.01 * E,
            "stabilized hourglass energy"
        );
    }

    #[test]
    fn face_pressure_resultant() {
        // Planar faces: resultant = −p·A·n (magnitude p·A, pointing
        // inward), for every face of every kind.
        let p = 3.0e6;
        for kind in KINDS {
            // Regular shapes have planar faces (exact resultant); the
            // distorted samples have warped quad faces, where
            // |∫n dA| < A strictly.
            let (el, coords) = sample(kind);
            let coords = match kind {
                SolidKind::Hex8 => HEX_SIGNS
                    .iter()
                    .map(|s| [0.5 * (s[0] + 1.0), 0.5 * (s[1] + 1.0), 0.5 * (s[2] + 1.0)])
                    .collect(),
                SolidKind::Wedge6 => vec![
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 1.0],
                    [0.0, 1.0, 1.0],
                ],
                _ => coords,
            };
            let centroid = el.centroid(&coords).unwrap();
            for face in 0..kind.n_faces() {
                let f = el.face_pressure_loads(&coords, face, p).unwrap();
                let mut resultant = [0.0; 3];
                for i in 0..kind.n_nodes() {
                    for a in 0..3 {
                        resultant[a] += f[6 * i + a];
                    }
                }
                let area = el.face_area(&coords, face).unwrap();
                let mag = resultant.iter().map(|v| v * v).sum::<f64>().sqrt();
                assert!(
                    close(mag, p * area, 1e-9),
                    "{kind:?} face {face}: |F| {mag:e} vs pA {:e}",
                    p * area
                );
                let fnodes = el.face_nodes(face).unwrap();
                let mut fc = [0.0; 3];
                for &i in fnodes {
                    for a in 0..3 {
                        fc[a] += coords[i][a] / fnodes.len() as f64;
                    }
                }
                let inward: f64 = (0..3).map(|a| resultant[a] * (centroid[a] - fc[a])).sum();
                assert!(inward > 0.0, "{kind:?} face {face} not inward");
            }
        }
    }

    #[test]
    fn body_force_and_mass_totals() {
        let b = [1.0, -2.0, 3.0];
        for kind in KINDS {
            let (el, coords) = sample(kind);
            let volume = el.volume(&coords).unwrap();
            let f = el.body_force_loads(&coords, b).unwrap();
            for a in 0..3 {
                let sum: f64 = (0..kind.n_nodes()).map(|i| f[6 * i + a]).sum();
                assert!(close(sum, b[a] * volume, 1e-10), "{kind:?} body force");
            }
            for consistent in [true, false] {
                let m = el.mass_matrix(&coords, consistent).unwrap();
                // Total mass in x: sum of the x-rows over x-columns.
                let mut total = 0.0;
                for i in 0..kind.n_nodes() {
                    for j in 0..kind.n_nodes() {
                        total += m[6 * i][6 * j];
                    }
                }
                assert!(
                    close(total, el.density() * volume, 1e-10),
                    "{kind:?} mass consistent={consistent}"
                );
                // Rotational mass is zero.
                assert_eq!(m[3][3], 0.0);
            }
        }
    }

    #[test]
    fn principal_and_von_mises() {
        // Uniaxial + shear with known principals.
        let pt = SolidPointResult::from_stress_strain([100.0, 0.0, 0.0, 50.0, 0.0, 0.0], [0.0; 6]);
        let r = (50.0f64).hypot(50.0);
        assert!(close(pt.principal[0], 50.0 + r, 1e-12));
        assert!(close(pt.principal[1], 0.0, 1e-12));
        assert!(close(pt.principal[2], 50.0 - r, 1e-12));
        assert!(close(
            pt.von_mises,
            (100.0f64.powi(2) + 3.0 * 50.0f64.powi(2)).sqrt(),
            1e-12
        ));
        // Hydrostatic: von Mises zero, principals equal.
        let pt = SolidPointResult::from_stress_strain([-7.0, -7.0, -7.0, 0.0, 0.0, 0.0], [0.0; 6]);
        assert!(close(pt.von_mises, 0.0, 1e-12));
        assert!(pt.principal.iter().all(|&v| close(v, -7.0, 1e-12)));
        assert!(close(pt.mean_stress, -7.0, 1e-12));
    }
}
