//! 2D Euler-Bernoulli Beam FEM
//!
//! Implements a 2D frame/beam element with 3 DOF per node: [u, v, θ]
//! where u = axial displacement, v = transverse displacement, θ = rotation.
//!
//! The element has 6 DOF total: [u_i, v_j, θ_i, u_j, v_j, θ_j]
//!
//! Uses engineering-mnemonic local variable names (`L`, `E`, `A`, `I`, `P`,
//! `T`, `N1`..`N4`, etc.) throughout, so `non_snake_case` is allowed here.
#![allow(non_snake_case)]

use section_properties::fea::{
    SparseMatrix,
    solver::{LinearSolver, SolverError, SolverRegistry, SolverSelection},
};
use section_properties::geometry::Point;
use section_properties::material::Material;

/// Beam cross-section properties for 2D Euler-Bernoulli beam
#[derive(Debug, Clone, Copy)]
pub struct BeamSection {
    /// Cross-sectional area `m²`
    pub area: f64,
    /// Second moment of area about local z-axis (bending in local x-y plane) `m⁴`
    pub second_moment: f64,
}

impl BeamSection {
    /// Create a new beam section
    pub fn new(area: f64, second_moment: f64) -> Self {
        Self {
            area,
            second_moment,
        }
    }

    /// Create from a rectangle section
    pub fn rectangle(width: f64, height: f64) -> Self {
        let area = width * height;
        let second_moment = width * height.powi(3) / 12.0;
        Self {
            area,
            second_moment,
        }
    }

    /// Create from a circular section
    pub fn circle(radius: f64) -> Self {
        let area = std::f64::consts::PI * radius * radius;
        let second_moment = std::f64::consts::PI * radius.powi(4) / 4.0;
        Self {
            area,
            second_moment,
        }
    }

    /// Create from a circular hollow section
    pub fn circle_hollow(outer_radius: f64, inner_radius: f64) -> Self {
        let area =
            std::f64::consts::PI * (outer_radius * outer_radius - inner_radius * inner_radius);
        let second_moment =
            std::f64::consts::PI * (outer_radius.powi(4) - inner_radius.powi(4)) / 4.0;
        Self {
            area,
            second_moment,
        }
    }

    /// Create from [`section_properties::SectionProperties`] for a beam aligned with the
    /// **global x-axis**.
    ///
    /// The second moment of area is `props.ix = ∫y² dA`, which resists
    /// bending in the global x-y plane about the z-axis — the correct
    /// inertia for a horizontal member whose local x coincides with global x.
    ///
    /// For a vertical member (local x = global y), use
    /// [`Self::from_section_properties_y`] instead. A blind
    /// `From<SectionProperties>` implementation is intentionally **not**
    /// provided because choosing the wrong axis produces silently incorrect
    /// results.
    pub fn from_section_properties_x(props: &section_properties::SectionProperties) -> Self {
        Self {
            area: props.area,
            second_moment: props.ix,
        }
    }

    /// Create from [`section_properties::SectionProperties`] for a beam aligned with the
    /// **global y-axis**.
    ///
    /// The second moment of area is `props.iy = ∫x² dA`, which resists
    /// bending in the global x-y plane about the z-axis — the correct
    /// inertia for a vertical member whose local x coincides with global y.
    ///
    /// For a horizontal member (local x = global x), use
    /// [`Self::from_section_properties_x`] instead.
    pub fn from_section_properties_y(props: &section_properties::SectionProperties) -> Self {
        Self {
            area: props.area,
            second_moment: props.iy,
        }
    }
}

/// Internal section forces `N`, `V`, `M` at a point along a beam element.
///
/// All quantities below are expressed in the element's LOCAL coordinate
/// system (see [`BeamElement::local_stiffness`] for the local axes and DOF
/// ordering).
///
/// # Sign convention
///
/// - [`axial`](Self::axial): axial internal force, **tension positive** —
///   positive pulls the material apart along +x, the `node_i -> node_j`
///   direction.
/// - [`shear`](Self::shear): transverse shear internal force, defined so that
///   `d(moment)/dx = shear` and `d(shear)/dx = q`, where `q` is the local
///   transverse load intensity (positive upward, i.e. local +y). Equivalently,
///   with `q_down` = downward load per length, `d(shear)/dx = -q_down`.
/// - [`moment`](Self::moment): bending moment, **sagging positive**
///   (`moment = E·I·v''` for a horizontal element with local +y up).
///
/// These are internal *resultants at a section*, and are a different concept
/// from the element-on-node equilibrium forces returned by
/// [`BeamSolver::element_end_forces`]. At the element ends the two are related
/// by explicit sign factors documented on
/// [`BeamSolver::element_section_forces`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionForces {
    /// Axial internal force (tension positive) `N`
    pub axial: f64,
    /// Transverse shear internal force `N`; satisfies `d(moment)/dx = shear`
    pub shear: f64,
    /// Bending moment (sagging positive) `Nm`
    pub moment: f64,
}

impl SectionForces {
    /// Create a section-force triple
    pub fn new(axial: f64, shear: f64, moment: f64) -> Self {
        Self {
            axial,
            shear,
            moment,
        }
    }
}

/// One sampled point of a beam internal-force diagram.
///
/// Produced by [`BeamSolver::sample_element_forces`] and
/// [`BeamSolver::sample_beam_forces`]. The sample is a thin record over
/// [`SectionForces`]; the diagram API samples
/// [`BeamSolver::element_section_forces`] and never interpolates nodal forces.
///
/// # Coordinates
///
/// - [`element_index`](Self::element_index): element index in the model
///   (`BeamModel::elements` order).
/// - [`xi`](Self::xi): element-local normalized coordinate in `[0, 1]`
///   (`xi = 0` at the element's `node_i`, `xi = 1` at `node_j`).
/// - [`x`](Self::x): beam arclength measured from the start of element 0
///   (element 0's `node_i`), accumulated in model order:
///   `x = Σ_{e < element_index} length(e) + xi · length(element_index)`.
///   This is a physical beam distance, not an element-local coordinate, so
///   adjacent elements produce **duplicate** `x` values at a shared node
///   (element `i` at `xi = 1` and element `i+1` at `xi = 0`). Duplicates are
///   intentional and are never removed.
///
/// # Section forces
///
/// [`section_forces`](Self::section_forces) are the beam-LOCAL `N`, `V`, `M`
/// from [`SectionForces`] (same sign convention; not transformed to global
/// axes). At an interior point load they follow the existing left-limit
/// convention of [`BeamSolver::element_section_forces`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamForceSample {
    /// Element index in model order.
    pub element_index: usize,
    /// Element-local normalized coordinate, `0` at `node_i`, `1` at `node_j`.
    pub xi: f64,
    /// Beam arclength from the start of element 0 (see type docs).
    pub x: f64,
    /// Local section forces `N`, `V`, `M` at this sample.
    pub section_forces: SectionForces,
}

/// A sampled beam internal-force diagram (recoverable via
/// [`BeamSolver::beam_force_diagram`]).
///
/// This is a plain container of [`BeamForceSample`] points in model order. It
/// deliberately performs **no** interpolation, and exposes no plotting or GUI
/// functionality; a future visualization layer consumes [`samples`](Self::samples)
/// (each carrying its own `x` coordinate) directly.
#[derive(Debug, Clone)]
pub struct BeamForceDiagram {
    /// Samples in model order, element by element.
    pub samples: Vec<BeamForceSample>,
}

impl BeamForceDiagram {
    /// Create a diagram from pre-computed samples.
    pub fn new(samples: Vec<BeamForceSample>) -> Self {
        Self { samples }
    }

    /// Axial force `N` at every sample, in `samples` order.
    pub fn axial(&self) -> Vec<f64> {
        self.samples
            .iter()
            .map(|s| s.section_forces.axial)
            .collect()
    }

    /// Shear force `V` at every sample, in `samples` order.
    pub fn shear(&self) -> Vec<f64> {
        self.samples
            .iter()
            .map(|s| s.section_forces.shear)
            .collect()
    }

    /// Bending moment `M` at every sample, in `samples` order.
    pub fn moment(&self) -> Vec<f64> {
        self.samples
            .iter()
            .map(|s| s.section_forces.moment)
            .collect()
    }

    /// Beam arclength `x` at every sample, in `samples` order.
    pub fn x(&self) -> Vec<f64> {
        self.samples.iter().map(|s| s.x).collect()
    }
}

/// Nodal displacement of a beam node, in the GLOBAL coordinate system.
///
/// DOF ordering follows the rest of the beam module: `ux` (global x),
/// `uy` (global y), `rz` (rotation about global z, counter-clockwise
/// positive). Values are given in the user's consistent unit system. They are
/// **not** rotated into element-local axes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamNodalDisplacement {
    /// Displacement along global +x.
    pub ux: f64,
    /// Displacement along global +y.
    pub uy: f64,
    /// Rotation about global +z (counter-clockwise positive).
    pub rz: f64,
}

/// External support reaction at a constrained beam node, in the GLOBAL
/// coordinate system.
///
/// A reaction is the force/moment the support supplies to hold a constrained
/// DOF. It is a different concept from an element-on-node end force
/// ([`BeamSolver::element_end_forces`]) and from a section internal force
/// ([`SectionForces`]).
///
/// At a constrained DOF this is the support reaction. At a spring DOF it is
/// `-k·u`; at a free DOF it is the round-off residual of `K·u - f`. Signs are
/// such that, at global equilibrium, `Σ reactions + Σ applied loads = 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamReaction {
    /// Reaction force along global +x.
    pub fx: f64,
    /// Reaction force along global +y.
    pub fy: f64,
    /// Reaction moment about global +z (counter-clockwise positive).
    pub mz: f64,
}

/// Unified, read-only result view of an already-solved [`BeamSolver`].
///
/// Create one with [`BeamSolver::results`]. It is a thin **aggregation /
/// delegation layer**: every quantity is produced by the existing solver
/// methods, and none of the FEM mathematics is reimplemented here.
///
/// # When the solve happens
///
/// Constructing a `BeamAnalysisResult` does **not** solve anything. Call
/// [`BeamSolver::solve`] first; the result reflects the solver's current
/// displacement state.
///
/// # The three force concepts (kept distinct on purpose)
///
/// 1. **Support reaction** — [`BeamReaction`] / [`Self::reaction`]: the
///    external force supplied by a *support* at a constrained DOF (global
///    coordinates).
/// 2. **Element-on-node end force** — [`Self::element_end_forces`]: the 6
///    element equilibrium forces `[N_i, V_i, M_i, N_j, V_j, M_j]` acting at an
///    element's two nodes (local coordinates).
/// 3. **Section internal force** — [`Self::section_forces`]: the internal
///    resultants `N`, `V`, `M` at an arbitrary point `xi` inside an element
///    (local coordinates).
///
/// These are intentionally exposed through different types/methods and must
/// not be conflated.
///
/// # Ownership / cost
///
/// The result borrows the solver (`&BeamSolver`) and snapshots the reaction
/// vector once at construction; it never copies stiffness matrices. Accessors
/// are cheap: displacements are O(1), reactions are O(1) lookups into the
/// snapshot, and element/section/sampling calls delegate to the solver (they
/// perform the same work as the corresponding solver methods).
#[derive(Clone)]
pub struct BeamAnalysisResult<'a> {
    solver: &'a BeamSolver,
    /// Global reaction snapshot `R = K_original · u - f_global`, length `n_dof`.
    reactions: Vec<f64>,
}

impl std::fmt::Debug for BeamAnalysisResult<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BeamAnalysisResult")
            .field("nodes", &self.solver.model.nodes.len())
            .field("elements", &self.solver.model.elements.len())
            .finish_non_exhaustive()
    }
}

impl<'a> BeamAnalysisResult<'a> {
    /// Number of nodes in the analysed model.
    pub fn n_nodes(&self) -> usize {
        self.solver.model.nodes.len()
    }

    /// Number of elements in the analysed model.
    pub fn n_elements(&self) -> usize {
        self.solver.model.elements.len()
    }

    /// Name of the linear-solver backend used by the solve that produced this
    /// result (`"dense"`, `"skyline_ldlt"`, `"sparse_lu"`, `"cg"`, `"iccg"`,
    /// ...), or `None` if no linear system was solved (e.g. fully constrained).
    pub fn solver_name(&self) -> Option<&str> {
        self.solver.solver_name()
    }

    /// Raw global displacement vector, DOF-ordered
    /// `[ux0, uy0, rz0, ux1, uy1, rz1, ...]`.
    ///
    /// This is a borrowed view into the solver (no copy).
    pub fn displacements(&self) -> &[f64] {
        &self.solver.u_global
    }

    /// Nodal displacement (GLOBAL) at `node_index`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_index` is out of bounds.
    pub fn displacement(&self, node_index: usize) -> Result<BeamNodalDisplacement, FemError> {
        if node_index >= self.solver.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_index,
                self.solver.model.nodes.len().saturating_sub(1)
            )));
        }
        Ok(BeamNodalDisplacement {
            ux: self.solver.displacement(node_index, 0)?,
            uy: self.solver.displacement(node_index, 1)?,
            rz: self.solver.displacement(node_index, 2)?,
        })
    }

    /// Reaction (GLOBAL) at `node_index`, using the same convention as
    /// [`BeamSolver::reactions`].
    ///
    /// At a constrained DOF this is the support reaction. At a spring DOF it is
    /// the physical spring force `-k·u`. At a free DOF it is the round-off
    /// residual of the equilibrium equation, not a physical reaction.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_index` is out of bounds.
    pub fn reaction(&self, node_index: usize) -> Result<BeamReaction, FemError> {
        if node_index >= self.solver.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_index,
                self.solver.model.nodes.len().saturating_sub(1)
            )));
        }
        let base = self.solver.model.dof_index(node_index, 0);
        Ok(BeamReaction {
            fx: self.reactions[base],
            fy: self.reactions[base + 1],
            mz: self.reactions[base + 2],
        })
    }

    /// Element-on-node end forces in LOCAL coordinates for `element_index`:
    /// `[N_i, V_i, M_i, N_j, V_j, M_j]`.
    ///
    /// Delegates to the same recovery used by
    /// [`BeamSolver::element_end_forces`].
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `element_index` is out of bounds.
    pub fn element_end_forces(&self, element_index: usize) -> Result<[f64; 6], FemError> {
        self.solver.element_on_node_end_forces_local(element_index)
    }

    /// Section internal forces `N`, `V`, `M` (LOCAL) at `(element_index, xi)`.
    ///
    /// Thin delegation to [`BeamSolver::element_section_forces`] (single
    /// source of truth for the N/V/M equations).
    ///
    /// # Errors
    ///
    /// Same as [`BeamSolver::element_section_forces`].
    pub fn section_forces(&self, element_index: usize, xi: f64) -> Result<SectionForces, FemError> {
        self.solver.element_section_forces(element_index, xi)
    }

    /// Whole-beam force samples (Phase 2.5).
    ///
    /// Delegates to [`BeamSolver::sample_beam_forces`].
    ///
    /// # Errors
    ///
    /// Same as [`BeamSolver::sample_beam_forces`].
    pub fn sample_forces(&self, n_per_element: usize) -> Result<Vec<BeamForceSample>, FemError> {
        self.solver.sample_beam_forces(n_per_element)
    }

    /// Whole-beam force diagram (Phase 2.5).
    ///
    /// Delegates to [`BeamSolver::beam_force_diagram`].
    ///
    /// # Errors
    ///
    /// Same as [`BeamSolver::beam_force_diagram`].
    pub fn diagram(&self, n_per_element: usize) -> Result<BeamForceDiagram, FemError> {
        self.solver.beam_force_diagram(n_per_element)
    }

    /// Coordinates of a node, or `None` if the index is out of range.
    pub fn node_position(&self, node_index: usize) -> Option<section_properties::geometry::Point> {
        self.solver.node_position(node_index)
    }

    /// End-node indices of an element, or `None` if out of range.
    pub fn element_nodes(&self, element_index: usize) -> Option<(usize, usize)> {
        self.solver.element_nodes(element_index)
    }

    /// Global equilibrium check about the origin `(0, 0)`.
    ///
    /// Combines support reactions, global nodal loads and moments, and the
    /// global resultants of member distributed and point loads (transformed from
    /// member-local axes and applied at their true global locations).
    /// See [`crate::frame::EquilibriumReport`].
    ///
    /// This is the beam-level equivalent of
    /// [`crate::frame::FrameAnalysisResult::equilibrium`]; both share the same computation.
    pub fn equilibrium(&self) -> crate::frame::EquilibriumReport {
        crate::frame::compute_equilibrium(&self.solver.model, &self.reactions)
    }
}

/// Member end-release specification for a [`BeamElement`].
///
/// An end release removes the force-transfer between the member end and the
/// structural node for a specific local DOF. The most common case is a
/// **rotational release** (hinge/pin), which enforces the member-end moment
/// to be zero.
///
/// # End release vs. node support
///
/// An end release does **not** remove or constrain the node's DOF. The node
/// still has all 3 DOF (`Ux`, `Uy`, `Rz`). The release only affects how the
/// *member* contributes to the global stiffness and how it recovers end forces.
///
/// For example, if member AB has an end release at B (rotation), then:
/// - `M_AB(end B) = 0` — the member-end moment is zero.
/// - `B.Rz` still exists as a structural DOF and may receive stiffness
///   contributions from other members or support conditions.
///
/// This is fundamentally different from [`BeamModel::fix_dof`] which constrains
/// a *node* DOF to a prescribed value.
///
/// # Implementation
///
/// Releases are applied via **static condensation** of the element local
/// stiffness matrix. The released local DOFs are condensed out before
/// transformation to global coordinates, so the global system retains all
/// node DOFs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EndRelease {
    /// Release rotational DOF at start node (`node_i`): enforces `M_i = 0`.
    pub start_rotation: bool,
    /// Release rotational DOF at end node (`node_j`): enforces `M_j = 0`.
    pub end_rotation: bool,
}

impl EndRelease {
    /// No release — fully rigid member-end connections (default).
    pub const fn none() -> Self {
        Self {
            start_rotation: false,
            end_rotation: false,
        }
    }

    /// Release rotation at the start end only (pinned at `node_i`).
    pub const fn start_pin() -> Self {
        Self {
            start_rotation: true,
            end_rotation: false,
        }
    }

    /// Release rotation at the end end only (pinned at `node_j`).
    pub const fn end_pin() -> Self {
        Self {
            start_rotation: false,
            end_rotation: true,
        }
    }

    /// Release rotation at both ends (pinned–pinned).
    pub const fn both_pins() -> Self {
        Self {
            start_rotation: true,
            end_rotation: true,
        }
    }

    /// Whether any DOF is released.
    pub const fn is_empty(self) -> bool {
        !self.start_rotation && !self.end_rotation
    }

    /// Local DOF indices that are released: `θ_i = 2`, `θ_j = 5`.
    fn released_dofs(self) -> Vec<usize> {
        let mut r = Vec::new();
        if self.start_rotation {
            r.push(2);
        }
        if self.end_rotation {
            r.push(5);
        }
        r
    }
}

/// 2D Euler–Bernoulli beam element between two nodes.
///
/// Local axes: x from `node_i` to `node_j`, y transverse (positive up), with
/// counter-clockwise rotation. Element end forces are ordered
/// `[N_i, V_i, M_i, N_j, V_j, M_j]` in these local axes; see
/// [`BeamSolver::element_end_forces`] for the recovery formula.
#[derive(Debug, Clone)]
pub struct BeamElement {
    /// Node i index
    pub node_i: usize,
    /// Node j index
    pub node_j: usize,
    /// Material
    pub material: Material,
    /// Cross-section properties
    pub section: BeamSection,
    /// End releases for this member. Default is [`EndRelease::none`] (rigid
    /// connections).
    pub end_release: EndRelease,
}

impl BeamElement {
    /// Create a new beam element with rigid end connections (no releases).
    pub fn new(
        node_i: usize,
        node_j: usize,
        material: Material,
        section: BeamSection,
    ) -> Result<Self, FemError> {
        if node_i == node_j {
            return Err(FemError::InvalidModel(
                "Beam element cannot have same start and end node".to_string(),
            ));
        }
        Ok(Self {
            node_i,
            node_j,
            material,
            section,
            end_release: EndRelease::none(),
        })
    }

    /// Create a new beam element with the specified end releases.
    ///
    /// The releases are applied via static condensation of the element
    /// stiffness matrix. See [`EndRelease`] for the distinction between
    /// end releases and node support conditions.
    pub fn with_end_release(
        node_i: usize,
        node_j: usize,
        material: Material,
        section: BeamSection,
        end_release: EndRelease,
    ) -> Result<Self, FemError> {
        if node_i == node_j {
            return Err(FemError::InvalidModel(
                "Beam element cannot have same start and end node".to_string(),
            ));
        }
        Ok(Self {
            node_i,
            node_j,
            material,
            section,
            end_release,
        })
    }

    /// Get element length from node coordinates
    pub fn length(&self, node_i: Point, node_j: Point) -> f64 {
        let dx = node_j.x - node_i.x;
        let dy = node_j.y - node_i.y;
        (dx * dx + dy * dy).sqrt()
    }

    /// Compute local stiffness matrix (6x6) in local coordinates
    ///
    /// Local DOF ordering: [u_i, v_i, θ_i, u_j, v_j, θ_j]
    ///
    /// Returns a 6x6 matrix in row-major order (`Vec<Vec<f64>>`)
    pub fn local_stiffness(&self, node_i: Point, node_j: Point) -> [[f64; 6]; 6] {
        let L = self.length(node_i, node_j);
        if L <= 0.0 {
            return [[0.0; 6]; 6];
        }

        let E = self.material.youngs_modulus;
        let A = self.section.area;
        let I = self.section.second_moment;

        let EA_L = E * A / L;
        let EI_L3 = E * I / L.powi(3);
        let EI_L2 = E * I / L.powi(2);
        let EI_L = E * I / L;

        // Standard 2D Euler-Bernoulli beam stiffness matrix
        // DOF order: [u_i, v_i, θ_i, u_j, v_j, θ_j]
        let mut k = [[0.0; 6]; 6];

        // Axial terms
        k[0][0] = EA_L;
        k[0][3] = -EA_L;
        k[3][0] = -EA_L;
        k[3][3] = EA_L;

        // Bending terms
        // v_i terms
        k[1][1] = 12.0 * EI_L3;
        k[1][2] = 6.0 * EI_L2;
        k[1][4] = -12.0 * EI_L3;
        k[1][5] = 6.0 * EI_L2;

        // θ_i terms
        k[2][1] = 6.0 * EI_L2;
        k[2][2] = 4.0 * EI_L;
        k[2][4] = -6.0 * EI_L2;
        k[2][5] = 2.0 * EI_L;

        // v_j terms
        k[4][1] = -12.0 * EI_L3;
        k[4][2] = -6.0 * EI_L2;
        k[4][4] = 12.0 * EI_L3;
        k[4][5] = -6.0 * EI_L2;

        // θ_j terms
        k[5][1] = 6.0 * EI_L2;
        k[5][2] = 2.0 * EI_L;
        k[5][4] = -6.0 * EI_L2;
        k[5][5] = 4.0 * EI_L;

        k
    }

    /// Compute coordinate transformation matrix (6x6)
    ///
    /// Transforms from global to local coordinates (u_local = T · u_global)
    /// Local DOF: [u_i, v_i, θ_i, u_j, v_j, θ_j]
    /// Global DOF: [U_i, V_i, Θ_i, U_j, V_j, Θ_j]
    pub fn transformation_matrix(&self, node_i: Point, node_j: Point) -> [[f64; 6]; 6] {
        let dx = node_j.x - node_i.x;
        let dy = node_j.y - node_i.y;
        let L = (dx * dx + dy * dy).sqrt();

        if L <= 0.0 {
            return [[0.0; 6]; 6];
        }

        let c = dx / L;
        let s = dy / L;

        // Transformation matrix T (6x6)
        // [ c  s  0  0  0  0 ]
        // [-s  c  0  0  0  0 ]
        // [ 0  0  1  0  0  0 ]
        // [ 0  0  0  c  s  0 ]
        // [ 0  0  0 -s  c  0 ]
        // [ 0  0  0  0  0  1 ]
        let mut T = [[0.0; 6]; 6];

        // Node i block
        T[0][0] = c;
        T[0][1] = s;
        T[1][0] = -s;
        T[1][1] = c;
        T[2][2] = 1.0;

        // Node j block
        T[3][3] = c;
        T[3][4] = s;
        T[4][3] = -s;
        T[4][4] = c;
        T[5][5] = 1.0;

        T
    }

    /// Rotate a **global** force (or load-intensity) vector into this element's
    /// **local** axes.
    ///
    /// Distributed loads and point loads are specified in LOCAL coordinates
    /// (local x along `node_i -> node_j`, local y transverse), while nodal
    /// forces are global — see `docs/beam_fem.md`. Use this helper when your
    /// input data is global, e.g.
    ///
    /// ```text
    /// let (qx, qy) = element.to_local_force(ni, nj, gx, gy)?;
    /// model.add_distributed_load(elem, qx, qy)?;
    /// ```
    ///
    /// A load intensity (N/m) transforms exactly like a force (N), so the same
    /// helper applies to both. This is a pure coordinate rotation: it changes
    /// no FEM convention and performs no calculation on the model.
    pub fn to_local_force(&self, node_i: Point, node_j: Point, gx: f64, gy: f64) -> (f64, f64) {
        let t = self.transformation_matrix(node_i, node_j);
        // u_local = T · u_global, restricted to the translational block:
        //   fx_local =  c·gx + s·gy
        //   fy_local = -s·gx + c·gy
        (t[0][0] * gx + t[0][1] * gy, t[1][0] * gx + t[1][1] * gy)
    }

    /// Element stiffness matrix (6x6) in **GLOBAL** coordinates.
    ///
    /// `k_global = Tᵀ · k_local · T`, with the DOF order
    /// `[ux_i, uy_i, rz_i, ux_j, uy_j, rz_j]` (global axes).
    pub fn global_stiffness(&self, node_i: Point, node_j: Point) -> [[f64; 6]; 6] {
        let k_local = self.local_stiffness(node_i, node_j);
        let T = self.transformation_matrix(node_i, node_j);

        // k_global = T^T * k_local * T
        let mut k_global = [[0.0; 6]; 6];

        for i in 0..6 {
            for j in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    for l in 0..6 {
                        sum += T[k][i] * k_local[k][l] * T[l][j];
                    }
                }
                k_global[i][j] = sum;
            }
        }

        k_global
    }

    // -----------------------------------------------------------------
    // End-release static condensation
    // -----------------------------------------------------------------

    /// Static-condense the released local DOFs from a 6×6 matrix.
    ///
    /// Given `K` partitioned into retained (c) and released (r) blocks:
    /// ```text
    /// K = [ K_cc  K_cr ]
    ///     [ K_rc  K_rr ]
    /// ```
    /// returns a 6×6 matrix where the retained block is
    /// `K_cc − K_cr · K_rr⁻¹ · K_rc` and the released rows/columns are zero.
    fn condense_matrix(&self, k: [[f64; 6]; 6]) -> [[f64; 6]; 6] {
        let released = self.end_release.released_dofs();
        if released.is_empty() {
            return k;
        }

        let mut is_released = [false; 6];
        for &r in &released {
            is_released[r] = true;
        }
        let retained: Vec<usize> = (0..6).filter(|&i| !is_released[i]).collect();

        let n_c = retained.len();
        let n_r = released.len();

        // Extract K_rr (n_r × n_r) and invert
        let mut k_rr = vec![vec![0.0; n_r]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (rj, &b) in released.iter().enumerate() {
                k_rr[ri][rj] = k[a][b];
            }
        }
        let k_rr_inv = invert_small(&k_rr);

        // Extract K_rc (n_r × n_c) and K_cr (n_c × n_r)
        let mut k_rc = vec![vec![0.0; n_c]; n_r];
        let mut k_cr = vec![vec![0.0; n_r]; n_c];
        for (ri, &a) in released.iter().enumerate() {
            for (ci, &b) in retained.iter().enumerate() {
                k_rc[ri][ci] = k[a][b];
                k_cr[ci][ri] = k[b][a];
            }
        }

        // K_cr * K_rr_inv * K_rc  (n_c × n_c)
        let mut correction = vec![vec![0.0; n_c]; n_c];
        for i in 0..n_c {
            for j in 0..n_c {
                let mut sum = 0.0;
                for ri in 0..n_r {
                    for rj in 0..n_r {
                        sum += k_cr[i][ri] * k_rr_inv[ri][rj] * k_rc[rj][j];
                    }
                }
                correction[i][j] = sum;
            }
        }

        // Build result: retained block = K_cc - correction, released = 0
        let mut result = [[0.0; 6]; 6];
        for (ci, &a) in retained.iter().enumerate() {
            for (cj, &b) in retained.iter().enumerate() {
                result[a][b] = k[a][b] - correction[ci][cj];
            }
        }
        result
    }

    /// Static-condense the released local DOFs from a 6-element load vector.
    ///
    /// Returns `f_c − K_cr · K_rr⁻¹ · f_r` in the retained positions and zero
    /// in the released positions.  `k_local` is the **un-condensed** local
    /// stiffness matrix needed to extract `K_cr` and `K_rr`.
    fn condense_vector(&self, f: [f64; 6], k_local: &[[f64; 6]; 6]) -> [f64; 6] {
        let released = self.end_release.released_dofs();
        if released.is_empty() {
            return f;
        }

        let mut is_released = [false; 6];
        for &r in &released {
            is_released[r] = true;
        }
        let retained: Vec<usize> = (0..6).filter(|&i| !is_released[i]).collect();

        let n_c = retained.len();
        let n_r = released.len();

        // K_rr
        let mut k_rr = vec![vec![0.0; n_r]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (rj, &b) in released.iter().enumerate() {
                k_rr[ri][rj] = k_local[a][b];
            }
        }
        let k_rr_inv = invert_small(&k_rr);

        // K_cr (n_c × n_r)
        let mut k_cr = vec![vec![0.0; n_r]; n_c];
        for (ci, &a) in retained.iter().enumerate() {
            for (ri, &b) in released.iter().enumerate() {
                k_cr[ci][ri] = k_local[a][b];
            }
        }

        // f_r
        let f_r: Vec<f64> = released.iter().map(|&a| f[a]).collect();

        // correction = K_cr * K_rr_inv * f_r  (n_c)
        let mut correction = vec![0.0; n_c];
        for i in 0..n_c {
            let mut sum = 0.0;
            for ri in 0..n_r {
                for rj in 0..n_r {
                    sum += k_cr[i][ri] * k_rr_inv[ri][rj] * f_r[rj];
                }
            }
            correction[i] = sum;
        }

        let mut result = [0.0; 6];
        for (ci, &a) in retained.iter().enumerate() {
            result[a] = f[a] - correction[ci];
        }
        result
    }

    /// Element stiffness matrix (6×6) in **GLOBAL** coordinates with end
    /// releases applied via static condensation.
    ///
    /// The condensation is performed in local coordinates before
    /// transformation: `K_global = Tᵀ · condense(K_local) · T`.
    pub(crate) fn released_global_stiffness(&self, node_i: Point, node_j: Point) -> [[f64; 6]; 6] {
        let k_local = self.local_stiffness(node_i, node_j);
        let k_condensed = self.condense_matrix(k_local);
        let t = self.transformation_matrix(node_i, node_j);

        let mut k_global = [[0.0; 6]; 6];
        for i in 0..6 {
            for j in 0..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    for l in 0..6 {
                        sum += t[k][i] * k_condensed[k][l] * t[l][j];
                    }
                }
                k_global[i][j] = sum;
            }
        }
        k_global
    }

    /// Consistent nodal load for uniform distributed load with end releases
    /// applied. Returns the condensed 6-element vector in local coordinates.
    /// Consistent nodal load for a trapezoidal distributed load with end
    /// releases applied. Returns the condensed 6-element vector in local
    /// coordinates.
    pub(crate) fn released_consistent_nodal_load_trapezoidal(
        &self,
        node_i: Point,
        node_j: Point,
        qx: f64,
        qx_end: f64,
        qy: f64,
        qy_end: f64,
    ) -> Result<[f64; 6], FemError> {
        let f_local =
            self.consistent_nodal_load_trapezoidal(node_i, node_j, qx, qx_end, qy, qy_end)?;
        if self.end_release.is_empty() {
            return Ok(f_local);
        }
        let k_local = self.local_stiffness(node_i, node_j);
        Ok(self.condense_vector(f_local, &k_local))
    }

    /// Consistent nodal load for a point load with end releases applied.
    /// Returns the condensed 6-element vector in local coordinates.
    pub(crate) fn released_consistent_nodal_load_point(
        &self,
        node_i: Point,
        node_j: Point,
        position: f64,
        fx: f64,
        fy: f64,
        mz: f64,
    ) -> Result<[f64; 6], FemError> {
        let f_local = self.consistent_nodal_load_point(node_i, node_j, position, fx, fy, mz)?;
        if self.end_release.is_empty() {
            return Ok(f_local);
        }
        let k_local = self.local_stiffness(node_i, node_j);
        Ok(self.condense_vector(f_local, &k_local))
    }

    /// Recover the released local DOF displacements from the nodal
    /// displacements and equivalent loads.
    ///
    /// Given `u_local` from the global solution (which contains the *node*
    /// rotations, not the member-end rotations), computes the actual
    /// member-end rotations for the released DOFs via the condensation
    /// condition `u_r = K_rr⁻¹ · (f_r − K_rc · u_c)`.
    ///
    /// For non-released elements this is a no-op (returns `u_local` unchanged).
    fn released_local_displacement(
        &self,
        u_local: [f64; 6],
        f_equiv: [f64; 6],
        k_local: &[[f64; 6]; 6],
    ) -> [f64; 6] {
        let released = self.end_release.released_dofs();
        if released.is_empty() {
            return u_local;
        }

        let mut is_released = [false; 6];
        for &r in &released {
            is_released[r] = true;
        }
        let retained: Vec<usize> = (0..6).filter(|&i| !is_released[i]).collect();

        let n_c = retained.len();
        let n_r = released.len();

        // K_rr and its inverse
        let mut k_rr = vec![vec![0.0; n_r]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (rj, &b) in released.iter().enumerate() {
                k_rr[ri][rj] = k_local[a][b];
            }
        }
        let k_rr_inv = invert_small(&k_rr);

        // K_rc (n_r × n_c)
        let mut k_rc = vec![vec![0.0; n_c]; n_r];
        for (ri, &a) in released.iter().enumerate() {
            for (ci, &b) in retained.iter().enumerate() {
                k_rc[ri][ci] = k_local[a][b];
            }
        }

        // u_c and f_r
        let u_c: Vec<f64> = retained.iter().map(|&a| u_local[a]).collect();
        let f_r: Vec<f64> = released.iter().map(|&a| f_equiv[a]).collect();

        // u_r = K_rr_inv * (f_r - K_rc * u_c)
        let mut rhs = vec![0.0; n_r];
        for ri in 0..n_r {
            let mut krc_uc = 0.0;
            for ci in 0..n_c {
                krc_uc += k_rc[ri][ci] * u_c[ci];
            }
            rhs[ri] = f_r[ri] - krc_uc;
        }
        let mut u_r = vec![0.0; n_r];
        for ri in 0..n_r {
            for rj in 0..n_r {
                u_r[ri] += k_rr_inv[ri][rj] * rhs[rj];
            }
        }

        let mut result = u_local;
        for (ri, &a) in released.iter().enumerate() {
            result[a] = u_r[ri];
        }
        result
    }

    /// Compute the consistent nodal load vector for a uniform distributed load
    /// (6 DOF) in LOCAL coordinates.
    ///
    /// This is a convenience wrapper around
    /// [`Self::consistent_nodal_load_trapezoidal`] with `qx_end = qx` and
    /// `qy_end = qy`.
    ///
    /// Local DOF ordering: `[u_i, v_i, θ_i, u_j, v_j, θ_j]`
    ///
    /// Sign convention:
    /// - `qx > 0`: tensile axial load (pulling beam in +x direction)
    /// - `qy > 0`: upward transverse load (in +y direction)
    ///
    /// Returns a 6-element vector in local coordinates.
    pub fn consistent_nodal_load(
        &self,
        node_i: Point,
        node_j: Point,
        qx: f64,
        qy: f64,
    ) -> Result<[f64; 6], FemError> {
        self.consistent_nodal_load_trapezoidal(node_i, node_j, qx, qx, qy, qy)
    }

    /// Compute consistent nodal load vector for a trapezoidal distributed load
    /// (6 DOF) in LOCAL coordinates.
    ///
    /// `qx` / `qy` are the intensities at `node_i`; `qx_end` / `qy_end` at
    /// `node_j`. The load varies linearly along the element. For
    /// `qx_end = qx` and `qy_end = qy` this reduces to the uniform case
    /// ([`Self::consistent_nodal_load`]).
    ///
    /// Local DOF ordering: `[u_i, v_i, θ_i, u_j, v_j, θ_j]`
    ///
    /// Returns a 6-element vector in local coordinates.
    pub fn consistent_nodal_load_trapezoidal(
        &self,
        node_i: Point,
        node_j: Point,
        qx: f64,
        qx_end: f64,
        qy: f64,
        qy_end: f64,
    ) -> Result<[f64; 6], FemError> {
        let L = self.length(node_i, node_j);
        if L <= 0.0 {
            return Err(FemError::InvalidInput(
                "Beam element has zero or negative length for distributed load".to_string(),
            ));
        }

        // Trapezoidal consistent nodal load (Hermite shape function integration).
        // Axial (linear shape functions):
        //   f_u_i = L*(2*qx + qx_end)/6, f_u_j = L*(qx + 2*qx_end)/6
        // Transverse (Hermite cubic shape functions):
        //   f_v_i = L*(7*qy + 3*qy_end)/20
        //   f_θ_i = L²*(3*qy + 2*qy_end)/60
        //   f_v_j = L*(3*qy + 7*qy_end)/20
        //   f_θ_j = -L²*(2*qy + 3*qy_end)/60
        let f_ui = L * (2.0 * qx + qx_end) / 6.0;
        let f_uj = L * (qx + 2.0 * qx_end) / 6.0;
        let f_vi = L * (7.0 * qy + 3.0 * qy_end) / 20.0;
        let f_ti = L * L * (3.0 * qy + 2.0 * qy_end) / 60.0;
        let f_vj = L * (3.0 * qy + 7.0 * qy_end) / 20.0;
        let f_tj = -L * L * (2.0 * qy + 3.0 * qy_end) / 60.0;

        Ok([
            f_ui, // u_i: axial
            f_vi, // v_i: transverse
            f_ti, // θ_i: moment (CCW positive)
            f_uj, // u_j: axial
            f_vj, // v_j: transverse
            f_tj, // θ_j: moment (CW negative)
        ])
    }

    /// Compute consistent nodal load vector for a point load at given position (6 DOF) in LOCAL coordinates
    ///
    /// Local DOF ordering: [u_i, v_i, θ_i, u_j, v_j, θ_j]
    /// Position is measured from node_i (0.0) to node_j (1.0)
    /// Sign convention:
    /// - fx > 0: tensile axial force (pulling in +x direction)
    /// - fy > 0: upward transverse force (in +y direction)
    /// - mz > 0: counterclockwise moment about z-axis (positive θ direction)
    ///
    /// Uses shape functions:
    /// - Axial: linear shape functions N1 = 1-ξ, N2 = ξ
    /// - Transverse: Hermite cubic shape functions
    /// - Moment: shape functions for moment
    pub fn consistent_nodal_load_point(
        &self,
        node_i: Point,
        node_j: Point,
        position: f64,
        fx: f64,
        fy: f64,
        mz: f64,
    ) -> Result<[f64; 6], FemError> {
        let L = self.length(node_i, node_j);
        if L <= 0.0 {
            return Err(FemError::InvalidInput(
                "Beam element has zero or negative length for point load".to_string(),
            ));
        }
        if !(0.0..=1.0).contains(&position) {
            return Err(FemError::InvalidInput(format!(
                "Point load position must be in [0, 1], got {}",
                position
            )));
        }

        let xi = position; // normalized position
        let one_minus_xi = 1.0 - xi;

        // Axial: linear shape functions
        // N1 = 1-ξ, N2 = ξ
        // f_u_i = fx * (1-ξ), f_u_j = fx * ξ
        let f_u_i = fx * one_minus_xi;
        let f_u_j = fx * xi;

        // Transverse: Hermite cubic shape functions
        // N1 = 1 - 3ξ² + 2ξ³
        // N2 = L(ξ - 2ξ² + ξ³)
        // N3 = 3ξ² - 2ξ³
        // N4 = L(-ξ² + ξ³)
        let xi2 = xi * xi;
        let xi3 = xi2 * xi;

        let N1 = 1.0 - 3.0 * xi2 + 2.0 * xi3;
        let N2 = L * (xi - 2.0 * xi2 + xi3);
        let N3 = 3.0 * xi2 - 2.0 * xi3;
        let N4 = L * (-xi2 + xi3);

        // f_v_i = fy * N1, f_θ_i = fy * N2
        // f_v_j = fy * N3, f_θ_j = fy * N4
        let f_v_i = fy * N1;
        let f_theta_i = fy * N2;
        let f_v_j = fy * N3;
        let f_theta_j = fy * N4;

        // Moment: shape functions for applied moment (from virtual work: δW = M * δθ(x_p))
        // Rotation shape functions: θ(x) = dN1/dx * v_i + dN2/dx * θ_i + dN3/dx * v_j + dN4/dx * θ_j
        // M1 = dN1/dx = (6/L)(ξ² - ξ) = -(6/L)ξ(1-ξ)
        // M2 = dN2/dx = 1 - 4ξ + 3ξ²
        // M3 = dN3/dx = (6/L)(ξ - ξ²) = (6/L)ξ(1-ξ)
        // M4 = dN4/dx = -2ξ + 3ξ²
        // For a point moment mz at ξ, the equivalent nodal loads are:
        // f_v_i = mz * M1 = -6mz/L * ξ(1-ξ)
        // f_θ_i = mz * M2 = mz * (1 - 4ξ + 3ξ²)
        // f_v_j = mz * M3 = 6mz/L * ξ(1-ξ)
        // f_θ_j = mz * M4 = mz * (-2ξ + 3ξ²)
        let one_minus_xi = 1.0 - xi;
        let f_v_i_moment = mz * (-6.0 * xi * one_minus_xi / L); // M1 = -(6/L)ξ(1-ξ)
        let f_theta_i_moment = mz * (1.0 - 4.0 * xi + 3.0 * xi2); // M2 = 1 - 4ξ + 3ξ²
        let f_v_j_moment = mz * (6.0 * xi * one_minus_xi / L); // M3 = (6/L)ξ(1-ξ)
        let f_theta_j_moment = mz * (-2.0 * xi + 3.0 * xi2); // M4 = -2ξ + 3ξ²

        Ok([
            f_u_i,                        // u_i: axial
            f_v_i + f_v_i_moment,         // v_i: transverse + moment
            f_theta_i + f_theta_i_moment, // θ_i: rotation + moment
            f_u_j,                        // u_j: axial
            f_v_j + f_v_j_moment,         // v_j: transverse + moment
            f_theta_j + f_theta_j_moment, // θ_j: rotation + moment
        ])
    }
}

/// Beam node with 3 DOF: `[u, v, θ]`.
///
/// The `id` field is the node's index in the [`BeamModel::nodes`] vector and
/// determines its global DOF mapping: `dof(node, d) = 3*id + d`.
#[derive(Debug, Clone, Copy)]
pub struct BeamNode {
    /// Node index (position in the model's node list)
    pub id: usize,
    /// X coordinate `m`
    pub x: f64,
    /// Y coordinate `m`
    pub y: f64,
}

impl BeamNode {
    /// Create a new beam node at `(x, y)` with the given `id`.
    ///
    /// The `id` should match the node's intended position in the model's node
    /// list (0, 1, 2, …).
    pub fn new(id: usize, x: f64, y: f64) -> Self {
        Self { id, x, y }
    }

    /// Return the node's coordinates as a [`Point`].
    pub fn point(&self) -> Point {
        Point::new(self.x, self.y)
    }
}

/// Invert a small dense matrix (1×1 or 2×2) used for end-release condensation.
///
/// Panics for singular matrices or sizes > 2 — both are programming errors
/// since the released DOF set is at most `{θ_i, θ_j}` and the diagonal
/// entries `4·EI/L` are positive for valid elements.
fn invert_small(m: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = m.len();
    match n {
        1 => {
            let d = m[0][0];
            assert!(
                d.abs() > 1e-30,
                "singular 1×1 matrix in end-release condensation"
            );
            vec![vec![1.0 / d]]
        }
        2 => {
            let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
            assert!(
                det.abs() > 1e-30,
                "singular 2×2 matrix in end-release condensation"
            );
            let inv_det = 1.0 / det;
            vec![
                vec![m[1][1] * inv_det, -m[0][1] * inv_det],
                vec![-m[1][0] * inv_det, m[0][0] * inv_det],
            ]
        }
        _ => unreachable!("end-release condensation only supports ≤ 2 released DOFs"),
    }
}

/// Uniform distributed load on a beam element (in LOCAL coordinates).
///
/// Local coordinate system:
/// - x axis: along beam from node_i to node_j (axial direction)
/// - y axis: transverse direction (positive v)
/// - z axis: out of plane (rotation θ about z)
///
/// Sign convention:
/// - qx > 0: tensile axial load (pulling beam in +x direction)
/// - qy > 0: upward transverse load (in +y direction)
#[derive(Debug, Clone, Copy)]
pub struct DistributedLoad {
    /// Element index (index in elements Vec)
    pub element_idx: usize,
    /// Uniform axial load per unit length [N/m] in local x direction (start value)
    pub qx: f64,
    /// Uniform transverse load per unit length [N/m] in local y direction (start value)
    pub qy: f64,
    /// Axial load at `node_j` end [N/m]. Defaults to `qx` (uniform).
    pub qx_end: f64,
    /// Transverse load at `node_j` end [N/m]. Defaults to `qy` (uniform).
    pub qy_end: f64,
}

impl DistributedLoad {
    /// Create a new uniform distributed load on an element.
    ///
    /// This is equivalent to [`Self::trapezoidal`] with `qx_end = qx` and
    /// `qy_end = qy`.
    pub fn new(element_idx: usize, qx: f64, qy: f64) -> Self {
        Self {
            element_idx,
            qx,
            qy,
            qx_end: qx,
            qy_end: qy,
        }
    }

    /// Create a trapezoidal distributed load with different start and end
    /// intensities.
    ///
    /// `qx` / `qy` are the intensities at `node_i` (start); `qx_end` / `qy_end`
    /// are the intensities at `node_j` (end). The load varies linearly along
    /// the element.
    pub fn trapezoidal(element_idx: usize, qx: f64, qy: f64, qx_end: f64, qy_end: f64) -> Self {
        Self {
            element_idx,
            qx,
            qy,
            qx_end,
            qy_end,
        }
    }

    /// Uniform transverse load only (`qy`), in **LOCAL** element coordinates
    /// (`qy > 0` upward in local +y).
    pub fn transverse(element_idx: usize, qy: f64) -> Self {
        Self {
            element_idx,
            qx: 0.0,
            qy,
            qx_end: 0.0,
            qy_end: qy,
        }
    }

    /// Uniform axial load only (`qx`), in **LOCAL** element coordinates
    /// (`qx > 0` tensile, towards `node_j`).
    pub fn axial(element_idx: usize, qx: f64) -> Self {
        Self {
            element_idx,
            qx,
            qy: 0.0,
            qx_end: qx,
            qy_end: 0.0,
        }
    }
}

/// Temperature load on a 2D beam element.
///
/// The thermal expansion coefficient `α` is read from the element's
/// [`Material`](section_properties::Material) at solve time. A uniform
/// temperature change `ΔT` produces an axial force `N_th = E·A·α·ΔT`; a
/// temperature gradient `dT/dy` along the section height produces end
/// moments `M = E·I·α·(dT/dy)`.
///
/// Sign convention: `delta_t > 0` is heating (expansion restrained →
/// compression); `grad_y > 0` means the top is hotter than the bottom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureLoad {
    /// Element index (index in elements Vec).
    pub element_idx: usize,
    /// Uniform temperature change `ΔT` [K], positive = heating.
    pub delta_t: f64,
    /// Temperature gradient along local y `dT/dy` [K/m].
    pub grad_y: f64,
}

impl TemperatureLoad {
    /// Create a temperature load on an element.
    pub fn new(element_idx: usize, delta_t: f64, grad_y: f64) -> Self {
        Self {
            element_idx,
            delta_t,
            grad_y,
        }
    }
}

/// Point load applied at a specific position along an element in LOCAL coordinates
///
/// Local coordinate system:
/// - x axis: along beam from node_i to node_j (axial direction)
/// - y axis: transverse direction (positive v)
/// - z axis: out of plane (rotation θ about z)
///
/// Position is measured from node_i (x=0) to node_j (x=L)
///
/// Sign convention:
/// - fx > 0: tensile axial force (pulling in +x direction)
/// - fy > 0: upward transverse force (in +y direction)
/// - mz > 0: counterclockwise moment about z-axis (positive θ direction)
#[derive(Debug, Clone, Copy)]
pub struct PointLoad {
    /// Element index (index in elements Vec)
    pub element_idx: usize,
    /// Position along element from node_i (0.0 = node_i, 1.0 = node_j)
    pub position: f64,
    /// Axial force `N` in local x direction
    pub fx: f64,
    /// Transverse force `N` in local y direction
    pub fy: f64,
    /// Moment `Nm` about local z axis (positive = CCW)
    pub mz: f64,
}

impl PointLoad {
    /// Create a new point load on an element
    pub fn new(element_idx: usize, position: f64, fx: f64, fy: f64, mz: f64) -> Self {
        Self {
            element_idx,
            position,
            fx,
            fy,
            mz,
        }
    }

    /// Create a transverse point force only, in **LOCAL** element coordinates
    /// (`fy > 0` upward in local +y).
    pub fn transverse_force(element_idx: usize, position: f64, fy: f64) -> Self {
        Self {
            element_idx,
            position,
            fx: 0.0,
            fy,
            mz: 0.0,
        }
    }

    /// Create an axial point force only, in **LOCAL** element coordinates
    /// (`fx > 0` tensile, towards `node_j`).
    pub fn axial_force(element_idx: usize, position: f64, fx: f64) -> Self {
        Self {
            element_idx,
            position,
            fx,
            fy: 0.0,
            mz: 0.0,
        }
    }

    /// Create a point moment only, in **LOCAL** element coordinates
    /// (`mz > 0` counter-clockwise).
    pub fn moment(element_idx: usize, position: f64, mz: f64) -> Self {
        Self {
            element_idx,
            position,
            fx: 0.0,
            fy: 0.0,
            mz,
        }
    }
}

/// Applied moment at a specific node (in GLOBAL coordinates)
///
/// Sign convention:
/// - value > 0: counterclockwise moment (positive θ direction)
#[derive(Debug, Clone, Copy)]
pub struct AppliedMoment {
    /// Node index (index in nodes Vec)
    pub node_idx: usize,
    /// Moment value `Nm` in global coordinates (positive = CCW)
    pub value: f64,
}

impl AppliedMoment {
    /// Create a new applied moment at `node_idx`.
    ///
    /// `value > 0` is counter-clockwise (positive `θ` direction).
    pub fn new(node_idx: usize, value: f64) -> Self {
        Self { node_idx, value }
    }
}

/// A single degree of freedom of a beam node.
///
/// Ergonomic typed alternative to the raw `0/1/2` DOF indices used by
/// `BeamModel::try_fix_dof` (and the crate-internal `dof_index` helper). The mapping is
/// fixed by the frozen Beam FEM contract (`docs/beam_fem.md`):
///
/// ```text
/// Dof::Ux -> 0   global translation along X
/// Dof::Uy -> 1   global translation along Y
/// Dof::Rz -> 2   global rotation about Z, counter-clockwise positive
/// ```
///
/// This is a naming layer only: the internal representation remains
/// `[ux, uy, rz]` in that order.
///
/// # Examples
///
/// ```rust
/// use structural_analysis::beam_fem::{BeamModel, BeamNode, Dof};
///
/// // Explicit, checked DOF references instead of raw 0/1/2 indices:
/// let mut model = BeamModel::new();
/// model.add_node(BeamNode::new(0, 0.0, 0.0));
/// model.try_fix(0, Dof::Uy, 0.0).unwrap();
///
/// assert_eq!(Dof::Ux.index(), 0);
/// assert_eq!(Dof::Uy.index(), 1);
/// assert_eq!(Dof::Rz.index(), 2);
/// assert_eq!(Dof::ALL, [Dof::Ux, Dof::Uy, Dof::Rz]);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dof {
    /// Global translation along X (`ux`).
    Ux,
    /// Global translation along Y (`uy`).
    Uy,
    /// Global rotation about Z (`rz`), counter-clockwise positive.
    Rz,
}

impl Dof {
    /// All three DOFs in the canonical ordering `[ux, uy, rz]`.
    pub const ALL: [Dof; 3] = [Dof::Ux, Dof::Uy, Dof::Rz];

    /// Raw index of this DOF inside a node: `dof(node, d) = 3*node + d`.
    pub const fn index(self) -> usize {
        match self {
            Self::Ux => 0,
            Self::Uy => 1,
            Self::Rz => 2,
        }
    }

    /// Human-readable name (`"ux"`, `"uy"`, `"rz"`).
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ux => "ux",
            Self::Uy => "uy",
            Self::Rz => "rz",
        }
    }
}

impl From<Dof> for usize {
    fn from(dof: Dof) -> Self {
        dof.index()
    }
}

impl TryFrom<usize> for Dof {
    type Error = FemError;

    /// Convert a raw DOF index into a [`Dof`].
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `value` is not 0, 1 or 2.
    fn try_from(value: usize) -> Result<Self, FemError> {
        match value {
            0 => Ok(Self::Ux),
            1 => Ok(Self::Uy),
            2 => Ok(Self::Rz),
            other => Err(FemError::InvalidInput(format!(
                "Invalid DOF: {} (must be 0, 1, or 2)",
                other
            ))),
        }
    }
}

/// Beam model with nodes, elements, loads, and boundary conditions.
///
/// # Conventions
///
/// - Each node has three **global** DOFs `[ux, uy, rz]`, ordered
///   `dof(node, d) = 3*node + d`; `rz` is counter-clockwise positive.
/// - Element local x runs from `node_i` to `node_j`, local y is transverse
///   (positive up so that local rotation is counter-clockwise).
/// - Load coordinate systems differ by kind: [`add_nodal_force`] is global,
///   [`add_distributed_load`] and [`add_point_load`] are **local**,
///   [`add_applied_moment`] is a **global** `theta` load.
///
/// # Snapshot semantics
///
/// [`BeamSolver::from_model`] clones the model and assembles the global
/// stiffness matrix and force vector once. Mutating a `BeamModel` after a
/// solver has been built does not affect that solver; build a new solver to
/// pick up changes. See `docs/beam_fem.md` for the full contract.
///
/// [`add_nodal_force`]: Self::add_nodal_force
/// [`add_distributed_load`]: Self::add_distributed_load
/// [`add_point_load`]: Self::add_point_load
/// [`add_applied_moment`]: Self::add_applied_moment
#[derive(Debug, Clone)]
pub struct BeamModel {
    /// Nodes
    pub nodes: Vec<BeamNode>,
    /// Elements
    pub elements: Vec<BeamElement>,
    /// Nodal forces: (node_idx, dof, value)
    /// dof: 0=u, 1=v, 2=θ
    /// node_idx is the index in the nodes Vec (0, 1, 2, ...)
    pub nodal_forces: Vec<(usize, usize, f64)>,
    /// Distributed loads on elements (in LOCAL coordinates)
    pub distributed_loads: Vec<DistributedLoad>,
    /// Point loads on elements (in LOCAL coordinates)
    pub point_loads: Vec<PointLoad>,
    /// Applied moments at nodes (in GLOBAL coordinates)
    pub applied_moments: Vec<AppliedMoment>,
    /// Temperature loads on elements (in LOCAL coordinates)
    pub temperature_loads: Vec<TemperatureLoad>,
    /// Fixed DOFs: (node_idx, dof, value) - value is the prescribed displacement (usually 0.0)
    /// node_idx is the index in the nodes Vec (0, 1, 2, ...)
    pub fixed_dofs: Vec<(usize, usize, f64)>,
    /// Spring supports: (node_idx, dof, stiffness)
    /// Spring stiffness is added to the global stiffness matrix diagonal.
    /// The DOF remains free; the spring provides finite restraint.
    pub spring_supports: Vec<(usize, usize, f64)>,
    /// Inclined rollers: (node_idx, nx, ny, prescribed_value)
    /// (nx, ny) is the constrained direction (auto-normalized).
    pub inclined_rollers: Vec<(usize, f64, f64, f64)>,
}

impl Default for BeamModel {
    fn default() -> Self {
        Self::new()
    }
}

impl BeamModel {
    /// Create an empty beam model with no nodes, elements, or loads.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            elements: Vec::new(),
            nodal_forces: Vec::new(),
            distributed_loads: Vec::new(),
            point_loads: Vec::new(),
            applied_moments: Vec::new(),
            temperature_loads: Vec::new(),
            fixed_dofs: Vec::new(),
            spring_supports: Vec::new(),
            inclined_rollers: Vec::new(),
        }
    }

    /// Add a node to the model.
    ///
    /// The node's `id` field should match its position in the node list
    /// (0, 1, 2, …) for the DOF mapping `dof(node, d) = 3*id + d` to be
    /// consistent.
    pub fn add_node(&mut self, node: BeamNode) {
        self.nodes.push(node);
    }

    /// Add a beam element (member) to the model.
    ///
    /// The element references nodes by index. Element indices are assigned
    /// sequentially (0, 1, 2, …) in the order they are added.
    pub fn add_element(&mut self, element: BeamElement) {
        self.elements.push(element);
    }

    /// Add nodal force.
    ///
    /// Panics if `node_idx` is out of bounds, `dof` is not 0/1/2, or `value`
    /// is not finite (programmer error). Use [`Self::try_add_nodal_force`] for
    /// a fallible version.
    pub fn add_nodal_force(&mut self, node_idx: usize, dof: usize, value: f64) {
        self.try_add_nodal_force(node_idx, dof, value)
            .unwrap_or_else(|e| panic!("{}", e));
    }

    /// Fallible counterpart of [`Self::add_nodal_force`]: returns a structured
    /// error for an out-of-bounds node index, an invalid DOF (must be 0, 1 or 2),
    /// or a non-finite force value, instead of panicking.
    pub fn try_add_nodal_force(
        &mut self,
        node_idx: usize,
        dof: usize,
        value: f64,
    ) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        if dof >= 3 {
            return Err(FemError::InvalidInput(format!(
                "Invalid DOF: {} (must be 0, 1, or 2)",
                dof
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Nodal force must be finite, got {}",
                value
            )));
        }
        self.nodal_forces.push((node_idx, dof, value));
        Ok(())
    }

    /// Fix a single DOF to a prescribed value.
    ///
    /// Panics if `node_idx` is out of bounds, `dof` is not 0/1/2, `value`
    /// is not finite, or the DOF already has a conflicting prescribed value
    /// (programmer error). Use [`Self::try_fix_dof`] for a fallible version.
    pub fn fix_dof(&mut self, node_idx: usize, dof: usize, value: f64) {
        self.try_fix_dof(node_idx, dof, value)
            .unwrap_or_else(|e| panic!("{}", e));
    }

    /// Fallible counterpart of [`Self::fix_dof`]: returns a structured error for
    /// an out-of-bounds node index, an invalid DOF (must be 0, 1 or 2), a
    /// non-finite prescribed value, or a conflicting existing prescribed
    /// displacement on the same DOF, instead of panicking.
    pub fn try_fix_dof(&mut self, node_idx: usize, dof: usize, value: f64) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        if dof >= 3 {
            return Err(FemError::InvalidInput(format!(
                "Invalid DOF: {} (must be 0, 1, or 2)",
                dof
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Prescribed value must be finite, got {}",
                value
            )));
        }
        for &(n, d, v) in &self.fixed_dofs {
            if n == node_idx && d == dof {
                let scale = (v.abs() + value.abs()).max(1.0);
                if (v - value).abs() > 1e-12 * scale {
                    return Err(FemError::ConflictingPrescribedDisplacement {
                        node_idx,
                        dof,
                        first_value: v,
                        conflicting_value: value,
                    });
                }
                return Ok(());
            }
        }
        self.fixed_dofs.push((node_idx, dof, value));
        Ok(())
    }

    /// Override (upsert) a prescribed displacement: if `(node_idx, dof)` is
    /// already constrained, replace its value; otherwise add a new constraint.
    ///
    /// Unlike [`Self::try_fix_dof`], this does **not** detect conflicting
    /// values — it silently replaces the previous prescription.  Use this when
    /// the caller explicitly intends to override (e.g. applying a support
    /// settlement after a full fix).
    pub fn try_override_dof(
        &mut self,
        node_idx: usize,
        dof: usize,
        value: f64,
    ) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        if dof >= 3 {
            return Err(FemError::InvalidInput(format!(
                "Invalid DOF: {} (must be 0, 1, or 2)",
                dof
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Prescribed value must be finite, got {}",
                value
            )));
        }
        for entry in &mut self.fixed_dofs {
            if entry.0 == node_idx && entry.1 == dof {
                entry.2 = value;
                return Ok(());
            }
        }
        self.fixed_dofs.push((node_idx, dof, value));
        Ok(())
    }

    /// Fix a node completely (all 3 DOFs to 0).
    ///
    /// Panics if `node_idx` is out of bounds or any DOF already has a
    /// conflicting prescribed value (programmer error). Use
    /// [`Self::try_fix_node`] for a fallible version.
    pub fn fix_node(&mut self, node_idx: usize) {
        self.try_fix_node(node_idx)
            .unwrap_or_else(|e| panic!("{}", e));
    }

    /// Fallible counterpart of [`Self::fix_node`]: returns a structured error
    /// for an out-of-bounds node index or a conflicting existing prescribed
    /// displacement on any of the node's DOFs, instead of panicking.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds.
    /// [`FemError::ConflictingPrescribedDisplacement`] if any DOF already
    /// has a conflicting prescribed value.
    pub fn try_fix_node(&mut self, node_idx: usize) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        self.try_fix_dof(node_idx, 0, 0.0)?;
        self.try_fix_dof(node_idx, 1, 0.0)?;
        self.try_fix_dof(node_idx, 2, 0.0)?;
        Ok(())
    }

    /// Typed counterpart of [`Self::try_fix_dof`]: constrain `(node_idx, dof)`
    /// to `value`.
    ///
    /// ```text
    /// model.try_fix(0, Dof::Uy, 0.0)?;   // == model.try_fix_dof(0, 1, 0.0)?
    /// ```
    ///
    /// `dof` is always a **global** DOF; there is no local DOF variant. This
    /// delegates to [`Self::try_fix_dof`] and therefore shares the same
    /// boundary-condition storage, validation and static-condensation path.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-bounds node index or a
    /// non-finite prescribed value.
    /// [`FemError::ConflictingPrescribedDisplacement`] if the DOF already
    /// has a conflicting prescribed value.
    pub fn try_fix(&mut self, node_idx: usize, dof: Dof, value: f64) -> Result<(), FemError> {
        self.try_fix_dof(node_idx, dof.index(), value)
    }

    /// Typed counterpart of [`Self::try_override_dof`]: override (upsert) the
    /// prescribed displacement for `(node_idx, dof)` to `value`.
    ///
    /// Unlike [`Self::try_fix`], this silently replaces any existing
    /// constraint on the same DOF instead of returning
    /// [`FemError::ConflictingPrescribedDisplacement`].
    pub fn try_override(&mut self, node_idx: usize, dof: Dof, value: f64) -> Result<(), FemError> {
        self.try_override_dof(node_idx, dof.index(), value)
    }

    /// Constrain all three DOFs of a node to the given prescribed values.
    ///
    /// Use this for a prescribed displacement/rotation (e.g. a support
    /// settlement such as `try_fix_node_with_values(0, 0.0, -0.01, 0.0)`); a
    /// fully fixed node is `try_fix_node_with_values(i, 0.0, 0.0, 0.0)`, which
    /// is what [`Self::try_fix_node`] does.
    ///
    /// This is a convenience wrapper: it delegates to [`Self::try_override_dof`]
    /// for `ux`, `uy` and `rz`, so it uses the same boundary-condition storage
    /// and the same static-condensation path. It does not add a second BC
    /// representation and does not change reaction recovery.  Any existing
    /// constraint on the same DOF is **replaced**.
    ///
    /// # Override vs conflict semantics
    ///
    /// Unlike [`Self::try_fix_node`], which delegates to [`Self::try_fix_dof`]
    /// and returns [`FemError::ConflictingPrescribedDisplacement`] when a DOF
    /// already has a different prescribed value, this method **silently
    /// replaces** the existing constraint.  This is intentional: the typical
    /// use case is applying a support settlement after an initial full fix
    /// (`try_fix_node(i)` → `try_fix_node_with_values(i, 0.0, -0.01, 0.0)`),
    /// where the override is the desired behaviour.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-bounds node index or any
    /// non-finite prescribed value. All inputs are validated **before** any
    /// boundary condition is recorded, so a rejected call leaves the model
    /// unchanged (no partially fixed node).
    pub fn try_fix_node_with_values(
        &mut self,
        node_idx: usize,
        ux: f64,
        uy: f64,
        rz: f64,
    ) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        for (dof, value) in [(Dof::Ux, ux), (Dof::Uy, uy), (Dof::Rz, rz)] {
            if !value.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "Prescribed value for {} must be finite, got {}",
                    dof.name(),
                    value
                )));
            }
        }
        self.try_override_dof(node_idx, Dof::Ux.index(), ux)?;
        self.try_override_dof(node_idx, Dof::Uy.index(), uy)?;
        self.try_override_dof(node_idx, Dof::Rz.index(), rz)?;
        Ok(())
    }

    /// Add a spring support at a node DOF.
    ///
    /// The spring stiffness is added to the global stiffness matrix diagonal;
    /// the DOF remains free and the spring provides finite restraint. The
    /// reaction at the spring DOF is `-k * u` (restoring force).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds, `dof` is not
    /// 0/1/2, or `stiffness` is not finite and positive.
    pub fn spring(&mut self, node_idx: usize, dof: Dof, stiffness: f64) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        if !stiffness.is_finite() || stiffness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "Spring stiffness must be finite and positive, got {stiffness}"
            )));
        }
        self.spring_supports
            .push((node_idx, dof.index(), stiffness));
        Ok(())
    }

    /// Add an inclined roller at a node.
    ///
    /// The roller constrains displacement in the direction `(nx, ny)` (auto-
    /// normalized). The orthogonal direction is free. A prescribed displacement
    /// `value` (default 0.0) may be given for support settlement.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds or `(nx, ny)`
    /// is zero.
    pub fn inclined_roller(
        &mut self,
        node_idx: usize,
        nx: f64,
        ny: f64,
        value: f64,
    ) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        let norm = (nx * nx + ny * ny).sqrt();
        if norm <= 0.0 || !norm.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Inclined roller direction ({nx}, {ny}) is zero or non-finite"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Inclined roller prescribed value must be finite, got {value}"
            )));
        }
        self.inclined_rollers.push((node_idx, nx, ny, value));
        Ok(())
    }

    pub(crate) fn validate_support_combinations(&self) -> Result<(), FemError> {
        let fixed: std::collections::HashSet<(usize, usize)> = self
            .fixed_dofs
            .iter()
            .map(|&(node, dof, _)| (node, dof))
            .collect();
        for &(node, dof, _) in &self.spring_supports {
            if fixed.contains(&(node, dof)) {
                return Err(FemError::InvalidModel(format!(
                    "spring support at node {node} DOF {dof} overlaps a prescribed constraint"
                )));
            }
            if dof < 2 && self.inclined_rollers.iter().any(|&(n, _, _, _)| n == node) {
                return Err(FemError::InvalidModel(format!(
                    "spring support at node {node} DOF {dof} overlaps an inclined roller"
                )));
            }
        }
        for &(node, _, _, _) in &self.inclined_rollers {
            if self.fixed_dofs.iter().any(|&(n, d, _)| n == node && d < 2) {
                return Err(FemError::InvalidModel(format!(
                    "inclined roller at node {node} overlaps a prescribed translation constraint"
                )));
            }
        }
        Ok(())
    }

    /// Add a distributed load on an element (in LOCAL coordinates)
    /// element_idx is the index in the elements Vec (0, 1, 2, ...)
    pub fn add_distributed_load(
        &mut self,
        element_idx: usize,
        qx: f64,
        qy: f64,
    ) -> Result<(), FemError> {
        if element_idx >= self.elements.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.elements.len().saturating_sub(1)
            )));
        }
        if !qx.is_finite() || !qy.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Distributed load must be finite, got qx = {}, qy = {}",
                qx, qy
            )));
        }
        self.distributed_loads
            .push(DistributedLoad::new(element_idx, qx, qy));
        Ok(())
    }

    /// Add a trapezoidal distributed load on an element (in LOCAL coordinates).
    ///
    /// `qx` / `qy` are the intensities at `node_i`; `qx_end` / `qy_end` at
    /// `node_j`. The load varies linearly along the element.
    pub fn add_trapezoidal_load(
        &mut self,
        element_idx: usize,
        qx: f64,
        qy: f64,
        qx_end: f64,
        qy_end: f64,
    ) -> Result<(), FemError> {
        if element_idx >= self.elements.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.elements.len().saturating_sub(1)
            )));
        }
        if !qx.is_finite() || !qy.is_finite() || !qx_end.is_finite() || !qy_end.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Trapezoidal load must be finite, got qx={}, qy={}, qx_end={}, qy_end={}",
                qx, qy, qx_end, qy_end
            )));
        }
        self.distributed_loads.push(DistributedLoad::trapezoidal(
            element_idx,
            qx,
            qy,
            qx_end,
            qy_end,
        ));
        Ok(())
    }

    /// Add a point load on an element (in LOCAL coordinates)
    /// element_idx is the index in the elements Vec (0, 1, 2, ...)
    /// position is measured from node_i (0.0) to node_j (1.0)
    pub fn add_point_load(
        &mut self,
        element_idx: usize,
        position: f64,
        fx: f64,
        fy: f64,
        mz: f64,
    ) -> Result<(), FemError> {
        if element_idx >= self.elements.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.elements.len().saturating_sub(1)
            )));
        }
        if !(0.0..=1.0).contains(&position) {
            return Err(FemError::InvalidInput(format!(
                "Point load position must be in [0, 1], got {}",
                position
            )));
        }
        if !fx.is_finite() || !fy.is_finite() || !mz.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Point load must be finite, got fx = {}, fy = {}, mz = {}",
                fx, fy, mz
            )));
        }
        self.point_loads
            .push(PointLoad::new(element_idx, position, fx, fy, mz));
        Ok(())
    }

    /// Add a point force only (transverse or axial) on an element.
    ///
    /// Components are **LOCAL** to the element (local x from `node_i` to
    /// `node_j`, local y transverse, positive up). Use
    /// [`BeamElement::to_local_force`] to convert global input data. `position`
    /// must be in `[0, 1]`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-bounds element, a `position`
    /// outside `[0, 1]`, or a non-finite component.
    pub fn add_point_force(
        &mut self,
        element_idx: usize,
        position: f64,
        fx: f64,
        fy: f64,
    ) -> Result<(), FemError> {
        self.add_point_load(element_idx, position, fx, fy, 0.0)
    }

    /// Add a point moment only on an element.
    ///
    /// `mz` is **LOCAL** to the element (`mz > 0` counter-clockwise) and
    /// `position` must be in `[0, 1]`. This is an element load, distinct from
    /// [`Self::add_applied_moment`], which is a nodal (global) moment that is
    /// never part of an element's equivalent load vector.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-bounds element, a `position`
    /// outside `[0, 1]`, or a non-finite value.
    pub fn add_point_moment(
        &mut self,
        element_idx: usize,
        position: f64,
        mz: f64,
    ) -> Result<(), FemError> {
        self.add_point_load(element_idx, position, 0.0, 0.0, mz)
    }

    /// Add an applied moment at a node (in GLOBAL coordinates).
    ///
    /// This is a nodal external load applied to the global `theta` DOF
    /// (`value > 0` counter-clockwise). It is **not** an element load: it never
    /// enters an element's equivalent nodal-load vector, so element end forces
    /// are unaffected by it except through the displacement field.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for an out-of-bounds node index or a
    /// non-finite value.
    pub fn add_applied_moment(&mut self, node_idx: usize, value: f64) -> Result<(), FemError> {
        if node_idx >= self.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.nodes.len().saturating_sub(1)
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "Applied moment must be finite, got {}",
                value
            )));
        }
        self.applied_moments
            .push(AppliedMoment::new(node_idx, value));
        Ok(())
    }

    /// Get total number of DOFs
    pub fn n_dof(&self) -> usize {
        self.nodes.len() * 3
    }

    /// Map (node_idx, dof) to global DOF index.
    ///
    /// Note: node_idx must be the index in the nodes Vec (0, 1, 2, ...).
    /// This is NOT an arbitrary user-defined ID. Node IDs are implicitly their
    /// position in the nodes vector.
    pub(crate) fn dof_index(&self, node_idx: usize, dof: usize) -> usize {
        node_idx * 3 + dof
    }
}

/// The condensed (boundary-conditioned) free-free stiffness system of a
/// [`BeamSolver`]: `K_ff` plus the reduced-index -> global-DOF map.
///
/// This is the **single** representation of the system that static
/// condensation produces and that the linear solver factorises. It is retained
/// so that structural diagnostics read the exact same matrix the solve path
/// built, rather than reassembling an identical-looking second copy: two
/// independent assemblies are mathematically equal but not necessarily
/// bit-identical, and a rank probe sitting at a relative tolerance floor is
/// exactly the kind of consumer that a ULP difference can flip.
///
/// Crate-internal on purpose - this is not part of the public surface. Its
/// fields are private: consumers read `K_ff` and the DOF map through the
/// read-only accessors so the retained system cannot be mutated from outside.
#[derive(Debug, Clone)]
pub(crate) struct ReducedSystem {
    /// The free-free stiffness block `K_ff` (already compressed).
    k_ff: SparseMatrix,
    /// Reduced DOF index -> global DOF index (`3 * node + dof`).
    free_to_global: Vec<usize>,
}

impl ReducedSystem {
    /// Retain a condensed system from an already-built `K_ff` and DOF map.
    pub(crate) fn new(k_ff: SparseMatrix, free_to_global: Vec<usize>) -> Self {
        Self {
            k_ff,
            free_to_global,
        }
    }

    /// The retained free-free stiffness block `K_ff`.
    pub(crate) fn k_ff(&self) -> &SparseMatrix {
        &self.k_ff
    }

    /// The retained reduced-index -> global-DOF map (`3 * node + dof`).
    pub(crate) fn free_to_global(&self) -> &[usize] {
        &self.free_to_global
    }
}

/// Assemble the global load vector from the four load collections, using
/// `model` for geometry (node coordinates, element connectivity, DOF mapping).
///
/// This is the single authoritative load-assembly routine — [`BeamSolver::from_model`]
/// calls it with the model's own loads, and the LoadCase/LoadCombination solve
/// paths call it with externally-provided loads. No equivalent-nodal-force
/// computation is duplicated.
pub(crate) fn assemble_global_load_vector(
    model: &BeamModel,
    nodal_forces: &[(usize, usize, f64)],
    distributed_loads: &[DistributedLoad],
    point_loads: &[PointLoad],
    applied_moments: &[AppliedMoment],
    temperature_loads: &[TemperatureLoad],
) -> Result<Vec<f64>, FemError> {
    let n_dof = model.n_dof();
    let mut f_global = vec![0.0; n_dof];

    // Nodal forces (global coordinates)
    for (node_id, dof, value) in nodal_forces {
        if *node_id >= model.nodes.len() {
            return Err(FemError::InvalidModel(format!(
                "Nodal force: node index {} out of bounds (max: {})",
                node_id,
                model.nodes.len().saturating_sub(1)
            )));
        }
        if *dof >= 3 {
            return Err(FemError::InvalidModel(format!(
                "Nodal force: DOF {} invalid (must be 0, 1, or 2)",
                dof
            )));
        }
        let idx = model.dof_index(*node_id, *dof);
        f_global[idx] += value;
    }

    // Distributed loads (local → global via consistent nodal forces)
    for dl in distributed_loads {
        if dl.element_idx >= model.elements.len() {
            return Err(FemError::InvalidModel(format!(
                "Distributed load: element index {} out of bounds (max: {})",
                dl.element_idx,
                model.elements.len().saturating_sub(1)
            )));
        }
        let element = &model.elements[dl.element_idx];
        let node_i = model.nodes[element.node_i].point();
        let node_j = model.nodes[element.node_j].point();

        let dx = node_j.x - node_i.x;
        let dy = node_j.y - node_i.y;
        let L = (dx * dx + dy * dy).sqrt();
        if L <= 0.0 {
            return Err(FemError::InvalidModel(format!(
                "Distributed load: beam element has zero or negative length (nodes {} and {} at same position)",
                element.node_i, element.node_j
            )));
        }

        let f_local = element.released_consistent_nodal_load_trapezoidal(
            node_i, node_j, dl.qx, dl.qx_end, dl.qy, dl.qy_end,
        )?;
        let T = element.transformation_matrix(node_i, node_j);

        let mut f_global_elem = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                f_global_elem[i] += T[j][i] * f_local[j];
            }
        }

        let dof_map = [
            model.dof_index(element.node_i, 0),
            model.dof_index(element.node_i, 1),
            model.dof_index(element.node_i, 2),
            model.dof_index(element.node_j, 0),
            model.dof_index(element.node_j, 1),
            model.dof_index(element.node_j, 2),
        ];

        for a in 0..6 {
            f_global[dof_map[a]] += f_global_elem[a];
        }
    }

    // Point loads (local → global via consistent nodal forces)
    for pl in point_loads {
        if pl.element_idx >= model.elements.len() {
            return Err(FemError::InvalidModel(format!(
                "Point load: element index {} out of bounds (max: {})",
                pl.element_idx,
                model.elements.len().saturating_sub(1)
            )));
        }
        let element = &model.elements[pl.element_idx];
        let node_i = model.nodes[element.node_i].point();
        let node_j = model.nodes[element.node_j].point();

        let dx = node_j.x - node_i.x;
        let dy = node_j.y - node_i.y;
        let L = (dx * dx + dy * dy).sqrt();
        if L <= 0.0 {
            return Err(FemError::InvalidModel(format!(
                "Point load: beam element has zero or negative length (nodes {} and {} at same position)",
                element.node_i, element.node_j
            )));
        }

        let f_local = element.released_consistent_nodal_load_point(
            node_i,
            node_j,
            pl.position,
            pl.fx,
            pl.fy,
            pl.mz,
        )?;
        let T = element.transformation_matrix(node_i, node_j);

        let mut f_global_elem = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                f_global_elem[i] += T[j][i] * f_local[j];
            }
        }

        let dof_map = [
            model.dof_index(element.node_i, 0),
            model.dof_index(element.node_i, 1),
            model.dof_index(element.node_i, 2),
            model.dof_index(element.node_j, 0),
            model.dof_index(element.node_j, 1),
            model.dof_index(element.node_j, 2),
        ];

        for a in 0..6 {
            f_global[dof_map[a]] += f_global_elem[a];
        }
    }

    // Applied moments (already in global coordinates, DOF 2 = θ)
    for am in applied_moments {
        if am.node_idx >= model.nodes.len() {
            return Err(FemError::InvalidModel(format!(
                "Applied moment: node index {} out of bounds (max: {})",
                am.node_idx,
                model.nodes.len().saturating_sub(1)
            )));
        }
        let idx = model.dof_index(am.node_idx, 2);
        f_global[idx] += am.value;
    }

    // Temperature loads (local → global via equivalent nodal forces)
    for tl in temperature_loads {
        if tl.element_idx >= model.elements.len() {
            return Err(FemError::InvalidModel(format!(
                "Temperature load: element index {} out of bounds (max: {})",
                tl.element_idx,
                model.elements.len().saturating_sub(1)
            )));
        }
        let element = &model.elements[tl.element_idx];
        let node_i = model.nodes[element.node_i].point();
        let node_j = model.nodes[element.node_j].point();

        let e = element.material.youngs_modulus;
        let alpha = element.material.thermal_expansion;
        let area = element.section.area;
        let inertia = element.section.second_moment;

        // Local equivalent nodal forces [u_i, v_i, θ_i, u_j, v_j, θ_j].
        // Uniform ΔT → axial force N_th = E·A·α·ΔT (restrained expansion → compression).
        // Gradient dT/dy → end moments M = E·I·α·(dT/dy).
        let n_th = e * area * alpha * tl.delta_t;
        let m_th = e * inertia * alpha * tl.grad_y;
        let f_local = [-n_th, 0.0, -m_th, n_th, 0.0, m_th];

        let T = element.transformation_matrix(node_i, node_j);
        let mut f_global_elem = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                f_global_elem[i] += T[j][i] * f_local[j];
            }
        }

        let dof_map = [
            model.dof_index(element.node_i, 0),
            model.dof_index(element.node_i, 1),
            model.dof_index(element.node_i, 2),
            model.dof_index(element.node_j, 0),
            model.dof_index(element.node_j, 1),
            model.dof_index(element.node_j, 2),
        ];
        for a in 0..6 {
            f_global[dof_map[a]] += f_global_elem[a];
        }
    }

    Ok(f_global)
}

/// Beam FEM solver using the unified `LinearSolver` abstraction.
///
/// Owns a snapshot of the model (cloned at construction), the assembled global
/// stiffness matrix, the global load vector, and the displacement solution.
/// Boundary conditions are enforced by static condensation — no penalty
/// parameters are used.
///
/// # Solver selection
///
/// The backend is chosen via [`SolverSelection`] (default: `Auto`). Use
/// [`Self::set_solver`] to override before calling [`Self::solve_configured`],
/// or pass a custom solver to [`Self::solve`].
///
/// # Complete workflow
///
/// ```rust
/// use structural_analysis::beam_fem::{BeamElement, BeamModel, BeamNode, BeamSection, BeamSolver, Dof};
/// use section_properties::material::Material;
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// // 1. model: unit cantilever (E = A = I = 1, L = 1)
/// let mut model = BeamModel::new();
/// model.add_node(BeamNode::new(0, 0.0, 0.0));
/// model.add_node(BeamNode::new(1, 1.0, 0.0));
/// model.add_element(BeamElement::new(
///     0,
///     1,
///     Material::new(1.0, 0.3, 1.0, "unit"),
///     BeamSection::new(1.0, 1.0),
/// )?);
///
/// // 2. boundary condition: clamp node 0 (typed DOF API)
/// model.try_fix_node_with_values(0, 0.0, 0.0, 0.0)?;
///
/// // 3. load: global transverse force at the tip
/// model.add_nodal_force(1, 1, -100.0);
///
/// // 4. solve
/// let mut solver = BeamSolver::from_model(&model)?;
/// solver.solve_configured()?;
///
/// // 5. post-process: typed displacement and reaction access
/// let uy = solver.displacement_dof(1, Dof::Uy)?; // -P L^3 / 3EI
/// let rz = solver.displacement_dof(1, Dof::Rz)?; // -P L^2 / 2EI
/// let ry = solver.reaction_dof(0, Dof::Uy)?; // +P
///
/// assert!((uy + 100.0 / 3.0).abs() < 1e-9);
/// assert!((rz + 50.0).abs() < 1e-9);
/// assert!((ry - 100.0).abs() < 1e-9);
/// # Ok(())
/// # }
/// ```
pub struct BeamSolver {
    /// Global stiffness matrix
    k_global: SparseMatrix,
    /// Global force vector
    f_global: Vec<f64>,
    /// Displacement solution
    u_global: Vec<f64>,
    /// Fixed DOFs (true if constrained)
    fixed_dofs: Vec<bool>,
    /// Prescribed values for constrained DOFs (None = 0.0, Some(value) = prescribed)
    prescribed_values: Vec<Option<f64>>,
    /// Original stiffness matrix (for reaction computation)
    k_original: SparseMatrix,
    /// Number of DOFs
    n_dof: usize,
    /// Model reference
    model: BeamModel,
    /// Configured solver selection (defaults to [`SolverSelection::Auto`]).
    solver_selection: SolverSelection,
    /// Name of the backend used by the most recent successful solve, if any.
    solver_name: Option<String>,
    /// The condensed free-free system retained by
    /// [`Self::apply_boundary_conditions`], if it has run. Populated before any
    /// backend is created or factorisation attempted, so it is available even
    /// after a failed solve.
    reduced: Option<ReducedSystem>,
    /// Per-node rotation (cos θ, sin θ) for inclined rollers, or None.
    /// The rotation transforms (Ux, Uy) → (U_n, U_t) where U_n is constrained.
    /// Displacements and reactions are transformed back to global on read.
    node_rotations: Vec<Option<(f64, f64)>>,
}

impl BeamSolver {
    /// Create a new `BeamSolver` from a `BeamModel`.
    ///
    /// Clones the model, assembles the global stiffness matrix, and applies
    /// boundary conditions (static condensation). The model can be mutated
    /// after this call without affecting the solver.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidModel`] if the model has no nodes, or if any
    /// element references a node index that is out of bounds.
    pub fn from_model(model: &BeamModel) -> Result<Self, FemError> {
        let n_dof = model.n_dof();
        if n_dof == 0 {
            return Err(FemError::InvalidModel("Model has no nodes".to_string()));
        }
        model.validate_support_combinations()?;

        // Validate element node indices
        for (elem_idx, element) in model.elements.iter().enumerate() {
            if element.node_i >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: node_i index {} out of bounds (max: {})",
                    elem_idx,
                    element.node_i,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if element.node_j >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: node_j index {} out of bounds (max: {})",
                    elem_idx,
                    element.node_j,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if element.node_i == element.node_j {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: node_i and node_j cannot be the same",
                    elem_idx
                )));
            }
        }

        // Validate node coordinates are finite.
        for (idx, node) in model.nodes.iter().enumerate() {
            if !node.x.is_finite() || !node.y.is_finite() {
                return Err(FemError::InvalidModel(format!(
                    "Node {} has non-finite coordinates: ({}, {})",
                    idx, node.x, node.y
                )));
            }
        }

        // Validate material and section parameters (finite and positive). These
        // have no fallible constructor, so this is the authoritative boundary;
        // it also covers elements built via struct literal.
        for (elem_idx, element) in model.elements.iter().enumerate() {
            let e = element.material.youngs_modulus;
            let a = element.section.area;
            let i = element.section.second_moment;
            if !e.is_finite() || e <= 0.0 {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: Young's modulus must be finite and positive, got {}",
                    elem_idx, e
                )));
            }
            if !a.is_finite() || a <= 0.0 {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: cross-section area must be finite and positive, got {}",
                    elem_idx, a
                )));
            }
            if !i.is_finite() || i <= 0.0 {
                return Err(FemError::InvalidModel(format!(
                    "Element {}: second moment of area must be finite and positive, got {}",
                    elem_idx, i
                )));
            }
        }

        // Validate that every load and prescribed value is finite. Model fields
        // are public, so this cannot be delegated solely to the add_* helpers.
        for (node_id, dof, value) in &model.nodal_forces {
            if !value.is_finite() {
                return Err(FemError::InvalidModel(format!(
                    "Nodal force at node {} DOF {} is non-finite: {}",
                    node_id, dof, value
                )));
            }
        }
        for dl in &model.distributed_loads {
            if !dl.qx.is_finite()
                || !dl.qy.is_finite()
                || !dl.qx_end.is_finite()
                || !dl.qy_end.is_finite()
            {
                return Err(FemError::InvalidModel(format!(
                    "Distributed load on element {} is non-finite: qx = {}, qy = {}, qx_end = {}, qy_end = {}",
                    dl.element_idx, dl.qx, dl.qy, dl.qx_end, dl.qy_end
                )));
            }
        }
        for pl in &model.point_loads {
            if !pl.fx.is_finite() || !pl.fy.is_finite() || !pl.mz.is_finite() {
                return Err(FemError::InvalidModel(format!(
                    "Point load on element {} is non-finite: fx = {}, fy = {}, mz = {}",
                    pl.element_idx, pl.fx, pl.fy, pl.mz
                )));
            }
        }
        for am in &model.applied_moments {
            if !am.value.is_finite() {
                return Err(FemError::InvalidModel(format!(
                    "Applied moment at node {} is non-finite: {}",
                    am.node_idx, am.value
                )));
            }
        }
        for (node_id, dof, value) in &model.fixed_dofs {
            if !value.is_finite() {
                return Err(FemError::InvalidModel(format!(
                    "Prescribed value at node {} DOF {} is non-finite: {}",
                    node_id, dof, value
                )));
            }
        }

        // Build global stiffness matrix
        let mut k_global = SparseMatrix::new(n_dof);

        // Assemble element stiffness matrices
        for element in &model.elements {
            let node_i = model.nodes[element.node_i].point();
            let node_j = model.nodes[element.node_j].point();

            // Check for zero-length beam
            let dx = node_j.x - node_i.x;
            let dy = node_j.y - node_i.y;
            let L = (dx * dx + dy * dy).sqrt();
            if L <= 0.0 {
                return Err(FemError::InvalidModel(format!(
                    "Beam element has zero or negative length (nodes {} and {} at same position)",
                    element.node_i, element.node_j
                )));
            }

            let k_global_elem = element.released_global_stiffness(node_i, node_j);

            // Map element DOFs to global DOFs
            let dof_map = [
                model.dof_index(element.node_i, 0), // u_i
                model.dof_index(element.node_i, 1), // v_i
                model.dof_index(element.node_i, 2), // θ_i
                model.dof_index(element.node_j, 0), // u_j
                model.dof_index(element.node_j, 1), // v_j
                model.dof_index(element.node_j, 2), // θ_j
            ];

            // Assemble into global matrix
            for a in 0..6 {
                for b in 0..6 {
                    let val = k_global_elem[a][b];
                    k_global.add(dof_map[a], dof_map[b], val);
                }
            }
        }

        let mut f_global = assemble_global_load_vector(
            model,
            &model.nodal_forces,
            &model.distributed_loads,
            &model.point_loads,
            &model.applied_moments,
            &model.temperature_loads,
        )?;

        // Fixed DOFs and prescribed values
        let mut fixed_dofs = vec![false; n_dof];
        let mut prescribed_values = vec![None; n_dof];
        for (node_id, dof, value) in &model.fixed_dofs {
            if *node_id >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "Fixed DOF: node index {} out of bounds (max: {})",
                    node_id,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if *dof >= 3 {
                return Err(FemError::InvalidModel(format!(
                    "Fixed DOF: DOF {} invalid (must be 0, 1, or 2)",
                    dof
                )));
            }
            let idx = model.dof_index(*node_id, *dof);
            fixed_dofs[idx] = true;
            prescribed_values[idx] = Some(*value);
        }

        // Inclined rollers: apply coordinate transformation to K_global and
        // f_global so the constraint becomes a single-DOF elimination.
        // The rotation R = [[c, s], [-s, c]] maps (Ux, Uy) → (U_n, U_t)
        // where U_n is the constrained direction. After transformation, mark
        // U_n as fixed. K_rot = R * K * R^T, f_rot = R * f.
        let mut node_rotations: Vec<Option<(f64, f64)>> = vec![None; model.nodes.len()];

        if !model.inclined_rollers.is_empty() {
            k_global.compress();
            let mut k_dense = vec![vec![0.0; n_dof]; n_dof];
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

            for &(node_idx, nx, ny, pres_val) in &model.inclined_rollers {
                if node_idx >= model.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "Inclined roller: node index {} out of bounds (max: {})",
                        node_idx,
                        model.nodes.len().saturating_sub(1)
                    )));
                }
                let norm = (nx * nx + ny * ny).sqrt();
                if norm <= 0.0 || !norm.is_finite() {
                    return Err(FemError::InvalidModel(format!(
                        "Inclined roller at node {node_idx}: direction ({nx}, {ny}) is zero or non-finite"
                    )));
                }
                let (c, s) = (nx / norm, ny / norm);
                if node_rotations[node_idx].is_some() {
                    return Err(FemError::InvalidModel(format!(
                        "Inclined roller at node {node_idx}: a roller is already defined at this node"
                    )));
                }
                node_rotations[node_idx] = Some((c, s));

                let i = model.dof_index(node_idx, 0);
                let j = model.dof_index(node_idx, 1);

                let kii = k_dense[i][i];
                let kij = k_dense[i][j];
                let kjj = k_dense[j][j];
                k_dense[i][i] = c * c * kii + 2.0 * c * s * kij + s * s * kjj;
                k_dense[i][j] = c * s * (kjj - kii) + (c * c - s * s) * kij;
                k_dense[j][i] = k_dense[i][j];
                k_dense[j][j] = s * s * kii - 2.0 * c * s * kij + c * c * kjj;

                for k in 0..n_dof {
                    if k == i || k == j {
                        continue;
                    }
                    let kik = k_dense[i][k];
                    let kjk = k_dense[j][k];
                    k_dense[i][k] = c * kik + s * kjk;
                    k_dense[j][k] = -s * kik + c * kjk;
                    k_dense[k][i] = k_dense[i][k];
                    k_dense[k][j] = k_dense[j][k];
                }

                let fi = f_global[i];
                let fj = f_global[j];
                f_global[i] = c * fi + s * fj;
                f_global[j] = -s * fi + c * fj;

                fixed_dofs[i] = true;
                prescribed_values[i] = Some(pres_val);
            }

            k_global = SparseMatrix::new(n_dof);
            for r in 0..n_dof {
                for col in 0..n_dof {
                    if k_dense[r][col].abs() > 0.0 {
                        k_global.add(r, col, k_dense[r][col]);
                    }
                }
            }
        }

        // Store original matrix for reaction computation (BEFORE springs are
        // added, so spring reactions are computed as -k*u via the residual).
        let k_original = k_global.clone();

        // Add spring stiffness to K_global diagonal (after k_original clone).
        for &(node_idx, dof, stiffness) in &model.spring_supports {
            if node_idx >= model.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "Spring support: node index {} out of bounds (max: {})",
                    node_idx,
                    model.nodes.len().saturating_sub(1)
                )));
            }
            if dof >= 3 {
                return Err(FemError::InvalidModel(format!(
                    "Spring support: DOF {} invalid (must be 0, 1, or 2)",
                    dof
                )));
            }
            if !stiffness.is_finite() || stiffness <= 0.0 {
                return Err(FemError::InvalidModel(format!(
                    "Spring support at node {node_idx} DOF {dof}: stiffness must be finite and positive, got {stiffness}"
                )));
            }
            let idx = model.dof_index(node_idx, dof);
            k_global.add(idx, idx, stiffness);
        }

        Ok(Self {
            k_global,
            f_global,
            u_global: vec![0.0; n_dof],
            fixed_dofs,
            prescribed_values,
            k_original,
            n_dof,
            model: model.clone(),
            solver_selection: SolverSelection::Auto,
            solver_name: None,
            reduced: None,
            node_rotations,
        })
    }

    /// Apply boundary conditions using static condensation (exact enforcement)
    /// and retain the condensed system in `self.reduced`.
    ///
    /// Returns `(f_reduced, constrained_indices, constrained_values)`. The
    /// condensed stiffness `K_ff` and the free-DOF map are **moved** into
    /// `self.reduced` (no clone): diagnostics read that retained system, and
    /// the solve path factorises a bit-identical copy of it (the single deep
    /// copy on the solve path) rather than a second, independently assembled
    /// matrix.
    fn apply_boundary_conditions(&mut self) -> (Vec<f64>, Vec<usize>, Vec<f64>) {
        let n = self.n_dof;
        let fixed = &self.fixed_dofs;
        let prescribed = &self.prescribed_values;

        // Identify free and constrained DOFs
        let mut free_dofs = Vec::new();
        let mut constrained_dofs = Vec::new();
        let mut constrained_values = Vec::new();
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n];

        for i in 0..n {
            if !fixed[i] {
                global_to_free[i] = Some(free_dofs.len());
                free_dofs.push(i);
                free_to_global.push(i);
            } else {
                let _constrained_idx = constrained_dofs.len();
                constrained_dofs.push(i);
                constrained_values.push(prescribed[i].unwrap_or(0.0));
            }
        }

        let n_free = free_dofs.len();
        if n_free == 0 {
            // All DOFs fixed - retain and return an empty system.
            self.reduced = Some(ReducedSystem::new(SparseMatrix::new(0), Vec::new()));
            return (Vec::new(), constrained_dofs, constrained_values);
        }

        // Extract free-free submatrix K_ff and force vector f_f
        let mut k_ff = SparseMatrix::new(n_free);
        let mut f_f = vec![0.0; n_free];

        // Compress original matrix to access CSR data
        let mut k_orig = self.k_global.clone();
        k_orig.compress();

        // Extract K_ff and compute K_fc * U_c directly
        let mut kfc_uc = vec![0.0; n_free];

        for (free_idx, &global_i) in free_dofs.iter().enumerate() {
            // Force vector
            f_f[free_idx] = self.f_global[global_i];

            // Stiffness matrix row
            let row_ptr = k_orig.row_ptr();
            let csr_cols = k_orig.csr_cols();
            let csr_vals = k_orig.csr_vals();

            for idx in row_ptr[global_i]..row_ptr[global_i + 1] {
                let global_j = csr_cols[idx];
                let val = csr_vals[idx];

                if let Some(free_j) = global_to_free[global_j] {
                    // free-free
                    k_ff.add(free_idx, free_j, val);
                } else if fixed[global_j] {
                    // free-constrained: accumulate K_fc * U_c directly
                    let constr_idx = constrained_dofs
                        .iter()
                        .position(|&x| x == global_j)
                        .unwrap();
                    kfc_uc[free_idx] += val * constrained_values[constr_idx];
                }
            }
        }

        k_ff.compress();

        // Compute reduced RHS: F_reduced = F_f - K_fc * U_c
        let mut f_reduced = f_f;
        for free_idx in 0..n_free {
            f_reduced[free_idx] -= kfc_uc[free_idx];
        }

        // Retain the condensed system for the solve path and read-only
        // diagnostics by *moving* the freshly built matrix and map (no clone).
        self.reduced = Some(ReducedSystem::new(k_ff, free_to_global));

        (f_reduced, constrained_dofs, constrained_values)
    }

    /// The condensed free-free system most recently built by
    /// [`Self::apply_boundary_conditions`]/[`Self::condense`], if it has run.
    ///
    /// The matrix is the exact one the solve path assembled and factorised -
    /// diagnostics must read this, never reassemble their own copy. `None` only
    /// before any condensation has happened on this solver.
    pub(crate) fn reduced_system(&self) -> Option<&ReducedSystem> {
        self.reduced.as_ref()
    }

    /// Copy the retained reduced system out for its one consuming use (the
    /// factorisation). This is the only deep copy of `K_ff` on the solve path;
    /// the retained original stays in `self.reduced` for diagnostics.
    ///
    /// Panics only if called before the system has been condensed, which the
    /// solve paths never do (`apply_boundary_conditions` runs first).
    fn retained_system_copy(&self) -> (SparseMatrix, Vec<usize>) {
        let retained = self
            .reduced
            .as_ref()
            .expect("apply_boundary_conditions retains the condensed system");
        (retained.k_ff().clone(), retained.free_to_global().to_vec())
    }

    /// Condense the boundary conditions and return the retained reduced system
    /// for read-only inspection.
    ///
    /// Semantics: the returned system is condensed from the solver's current
    /// model state. The **first** call runs the identical static-condensation
    /// code the solve path runs, so the returned matrix is bit-identical to the
    /// one a solve would factorise. A `BeamSolver` exposes no mutator that can
    /// change the assembled system (loads, supports and geometry are fixed in
    /// the `BeamModel` at construction; only the backend selection is settable,
    /// which does not affect `K_ff`), so repeated calls are **idempotent**:
    /// they return the already-retained system without re-condensing. It never
    /// panics.
    pub(crate) fn condense(&mut self) -> &ReducedSystem {
        if self.reduced.is_none() {
            self.apply_boundary_conditions();
        }
        self.reduced
            .as_ref()
            .expect("apply_boundary_conditions always retains the condensed system")
    }

    #[allow(dead_code)]
    fn find_diagonal_index(&self, matrix: &SparseMatrix, row: usize) -> Option<usize> {
        let row_ptr = matrix.row_ptr();
        let csr_cols = matrix.csr_cols();
        for idx in row_ptr[row]..row_ptr[row + 1] {
            if csr_cols[idx] == row {
                return Some(idx);
            }
        }
        None
    }

    /// Configure the solver selection used by [`Self::solve_configured`].
    ///
    /// Defaults to [`SolverSelection::Auto`]. Explicit selections are
    /// authoritative: if the requested backend cannot handle the condensed
    /// stiffness matrix, [`Self::solve_configured`] returns an error and does
    /// **not** substitute another backend.
    pub fn set_solver(&mut self, selection: SolverSelection) {
        self.solver_selection = selection;
    }

    /// The configured solver selection.
    pub fn solver_selection(&self) -> &SolverSelection {
        &self.solver_selection
    }

    /// Name of the backend used by the most recent **successful** solve.
    ///
    /// Semantics: the value describes the solution currently held by this
    /// solver. It is cleared before each solve attempt and set only when the
    /// solve completes successfully, so it is `None`:
    ///
    /// * before any solve;
    /// * after a failed solve attempt (no stale claim from an earlier run);
    /// * when the model was fully constrained and no linear system was solved.
    pub fn solver_name(&self) -> Option<&str> {
        self.solver_name.as_deref()
    }

    /// Transform `u_global`, `f_global`, and `k_original` back to global
    /// coordinates after solving in the rotated frame.
    ///
    /// For each node with an inclined roller, the forward rotation
    /// R = [[c, s], [-s, c]] maps (Ux, Uy) → (U_n, U_t). The inverse is
    /// R^T = [[c, -s], [s, c]]. Vectors transform as v = R^T * v_rot; the
    /// matrix transforms as K = R^T * K_rot * R (equivalent to the forward
    /// formula with (c, -s)).
    fn transform_back_to_global(&mut self) {
        if self.node_rotations.iter().all(|r| r.is_none()) {
            return;
        }

        for (node_idx, rotation) in self.node_rotations.iter().enumerate() {
            if let Some((c, s)) = rotation {
                let i = self.model.dof_index(node_idx, 0);
                let j = self.model.dof_index(node_idx, 1);
                let ui = self.u_global[i];
                let uj = self.u_global[j];
                self.u_global[i] = c * ui - s * uj;
                self.u_global[j] = s * ui + c * uj;
                let fi = self.f_global[i];
                let fj = self.f_global[j];
                self.f_global[i] = c * fi - s * fj;
                self.f_global[j] = s * fi + c * fj;
            }
        }

        let n = self.n_dof;
        let mut k_dense = vec![vec![0.0; n]; n];
        {
            let mut k_orig = self.k_original.clone();
            k_orig.compress();
            let row_ptr = k_orig.row_ptr();
            let csr_cols = k_orig.csr_cols();
            let csr_vals = k_orig.csr_vals();
            for r in 0..n {
                for idx in row_ptr[r]..row_ptr[r + 1] {
                    k_dense[r][csr_cols[idx]] = csr_vals[idx];
                }
            }
        }
        for (node_idx, rotation) in self.node_rotations.iter().enumerate() {
            if let Some((c, s)) = rotation {
                let i = self.model.dof_index(node_idx, 0);
                let j = self.model.dof_index(node_idx, 1);
                let kii = k_dense[i][i];
                let kij = k_dense[i][j];
                let kjj = k_dense[j][j];
                k_dense[i][i] = c * c * kii - 2.0 * c * s * kij + s * s * kjj;
                k_dense[i][j] = c * s * (kii - kjj) + (c * c - s * s) * kij;
                k_dense[j][i] = k_dense[i][j];
                k_dense[j][j] = s * s * kii + 2.0 * c * s * kij + c * c * kjj;
                for k in 0..n {
                    if k == i || k == j {
                        continue;
                    }
                    let kik = k_dense[i][k];
                    let kjk = k_dense[j][k];
                    k_dense[i][k] = c * kik - s * kjk;
                    k_dense[j][k] = s * kik + c * kjk;
                    k_dense[k][i] = k_dense[i][k];
                    k_dense[k][j] = k_dense[j][k];
                }
            }
        }
        self.k_original = SparseMatrix::new(n);
        for r in 0..n {
            for col in 0..n {
                if k_dense[r][col].abs() > 0.0 {
                    self.k_original.add(r, col, k_dense[r][col]);
                }
            }
        }
    }

    /// Factorize and expand a condensed system into the global solution.
    ///
    /// `k_ff`/`free_to_global` are the solver's retained system copied out for
    /// this one use - the only deep copy of `K_ff` on the solve path (the
    /// retained copy lives in `self.reduced` for diagnostics and is never
    /// duplicated again).
    fn factor_and_expand(
        &mut self,
        solver: &mut dyn LinearSolver,
        mut k_ff: SparseMatrix,
        f_reduced: Vec<f64>,
        free_to_global: Vec<usize>,
        constrained_dofs: Vec<usize>,
        constrained_values: Vec<f64>,
    ) -> Result<(), FemError> {
        if k_ff.n == 0 {
            // All DOFs fixed - just set prescribed values
            self.u_global = vec![0.0; self.n_dof];
            for (i, &global_idx) in constrained_dofs.iter().enumerate() {
                self.u_global[global_idx] = constrained_values[i];
            }
            self.transform_back_to_global();
            return Ok(());
        }

        k_ff.compress();
        solver.factor(&k_ff).map_err(FemError::from)?;

        let u_free = solver.solve(&f_reduced).map_err(FemError::from)?;

        // Expand solution back to full DOF space
        self.u_global = vec![0.0; self.n_dof];
        for (free_idx, &global_idx) in free_to_global.iter().enumerate() {
            self.u_global[global_idx] = u_free[free_idx];
        }
        for (i, &global_idx) in constrained_dofs.iter().enumerate() {
            self.u_global[global_idx] = constrained_values[i];
        }
        self.transform_back_to_global();
        Ok(())
    }

    /// Solve the system using the provided LinearSolver.
    ///
    /// The caller owns solver construction; [`Self::solve_configured`] instead
    /// uses the configured [`SolverSelection`].
    ///
    /// [`Self::solver_name`] is cleared at the start of this call and set only
    /// after the solve succeeds, so a failed solve never leaves stale
    /// observability implying a backend produced the current solution.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::SolverError`] if the solver fails to factor or solve
    /// the condensed system (e.g. singular or near-singular stiffness).
    pub fn solve(&mut self, solver: &mut dyn LinearSolver) -> Result<(), FemError> {
        self.solver_name = None;
        let (f_reduced, constrained_dofs, constrained_values) = self.apply_boundary_conditions();
        let (k_ff, free_to_global) = self.retained_system_copy();
        self.factor_and_expand(
            solver,
            k_ff,
            f_reduced,
            free_to_global,
            constrained_dofs,
            constrained_values,
        )?;
        self.solver_name = Some(solver.name().to_string());
        Ok(())
    }

    /// Solve using the configured [`SolverSelection`] (default [`Auto`]).
    ///
    /// The backend is chosen via [`SolverRegistry`] against the **condensed**
    /// (boundary-conditioned) stiffness matrix — the matrix that is actually
    /// factorized. Capability validation therefore sees the real system.
    ///
    /// # Errors
    ///
    /// All solver errors propagate as [`FemError::SolverError`]; an explicit
    /// invalid selection (e.g. a non-symmetric system with `skyline_ldlt`, or a
    /// matrix larger than the backend's `max_size`) returns an error and never
    /// silently switches backend.
    ///
    /// [`Self::solver_name`] is cleared before the solve is attempted and set
    /// only once it fully succeeds, so a failed attempt never leaves stale
    /// observability claiming the failed backend produced a solution.
    ///
    /// [`Auto`]: SolverSelection::Auto
    pub fn solve_configured(&mut self) -> Result<(), FemError> {
        self.solver_name = None;
        let (f_reduced, constrained_dofs, constrained_values) = self.apply_boundary_conditions();

        let n_free = self.reduced.as_ref().map_or(0, |r| r.k_ff().n);
        if n_free == 0 {
            self.u_global = vec![0.0; self.n_dof];
            for (i, &global_idx) in constrained_dofs.iter().enumerate() {
                self.u_global[global_idx] = constrained_values[i];
            }
            self.transform_back_to_global();
            return Ok(());
        }

        // The single copy of the retained matrix: the backend is selected
        // against it and it is the matrix the factorisation consumes (no
        // separate probe copy).
        let (k_ff, free_to_global) = self.retained_system_copy();

        let registry = SolverRegistry::default();
        let mut solver = registry
            .create_selected(&k_ff, &self.solver_selection)
            .map_err(FemError::from)?;
        let name = solver.name().to_string();

        self.factor_and_expand(
            &mut *solver,
            k_ff,
            f_reduced,
            free_to_global,
            constrained_dofs,
            constrained_values,
        )?;
        self.solver_name = Some(name);
        Ok(())
    }

    /// Solve using a **pre-factored** linear solver whose factorisation was
    /// produced by an earlier call to `solver.factor(&K_ff)` on a
    /// bit-identical condensed stiffness matrix.
    ///
    /// This is the factorisation-reuse path: `apply_boundary_conditions` still
    /// runs (it reduces the load vector and re-extracts `K_ff`), but the
    /// expensive `factor()` step is skipped — only `solve()` (back-substitution)
    /// is called.
    ///
    /// # Correctness contract
    ///
    /// The caller guarantees that `factored` was factored with a `K_ff` that is
    /// bit-identical to the one `apply_boundary_conditions` will extract from
    /// this solver's `k_global`.  This holds when the model geometry, elements,
    /// supports, springs, releases and inclined rollers are unchanged — only the
    /// load vector may differ.
    ///
    /// # Errors
    ///
    /// [`FemError::SolverError`] if the back-substitution fails.
    pub(crate) fn solve_pre_factored(
        &mut self,
        factored: &dyn LinearSolver,
    ) -> Result<(), FemError> {
        self.solver_name = None;
        let (f_reduced, constrained_dofs, constrained_values) = self.apply_boundary_conditions();

        let n_free = self.reduced.as_ref().map_or(0, |r| r.k_ff().n);
        if n_free == 0 {
            self.u_global = vec![0.0; self.n_dof];
            for (i, &global_idx) in constrained_dofs.iter().enumerate() {
                self.u_global[global_idx] = constrained_values[i];
            }
            self.transform_back_to_global();
            return Ok(());
        }

        let free_to_global = self
            .reduced
            .as_ref()
            .expect("apply_boundary_conditions retains the condensed system")
            .free_to_global()
            .to_vec();

        let u_free = factored.solve(&f_reduced).map_err(FemError::from)?;

        self.u_global = vec![0.0; self.n_dof];
        for (free_idx, &global_idx) in free_to_global.iter().enumerate() {
            self.u_global[global_idx] = u_free[free_idx];
        }
        for (i, &global_idx) in constrained_dofs.iter().enumerate() {
            self.u_global[global_idx] = constrained_values[i];
        }
        self.transform_back_to_global();
        self.solver_name = Some(factored.name().to_string());
        Ok(())
    }

    /// Displacement of a global DOF at a node (raw-index accessor).
    ///
    /// `dof` is a raw index in the **global** system: `0 = ux`, `1 = uy`,
    /// `2 = rz`; the assembled slot is `3*node_idx + dof`
    /// (`3*node_idx + dof`).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `dof` is not 0, 1, or 2.  Previously
    /// `dof >= 3` silently aliased into the following node's DOF slot; this
    /// is now rejected.  Prefer the typed [`Self::displacement_dof`] with
    /// [`Dof`] for compile-time safety.
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds.  Previously
    /// out-of-range node indices silently returned `Ok(0.0)`; this is now
    /// rejected for consistency with [`Self::displacement_dof`].
    ///
    /// Before a successful solve the whole displacement vector is zero, so
    /// a valid query returns `Ok(0.0)`.
    pub fn displacement(&self, node_idx: usize, dof: usize) -> Result<f64, FemError> {
        if dof >= 3 {
            return Err(FemError::InvalidInput(format!(
                "Invalid DOF index: {} (must be 0=Ux, 1=Uy, 2=Rz)",
                dof
            )));
        }
        if node_idx >= self.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.model.nodes.len().saturating_sub(1)
            )));
        }
        let idx = self.model.dof_index(node_idx, dof);
        if idx < self.u_global.len() {
            Ok(self.u_global[idx])
        } else {
            Ok(0.0)
        }
    }

    /// Typed counterpart of [`Self::displacement`]: displacement of `dof` at
    /// `node_idx`, in the **global** system.
    ///
    /// This is a direct extraction from the global displacement vector — no
    /// recalculation, so the value is exactly what [`Self::displacement`]
    /// returns for the corresponding raw index. Reading before a successful
    /// solve yields `0.0` (the displacement vector is initialised to zero).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds. (With a typed
    /// [`Dof`] an out-of-range DOF is impossible.)
    ///
    /// # Examples
    ///
    /// ```rust
    /// use structural_analysis::beam_fem::{BeamElement, BeamModel, BeamNode, BeamSection, BeamSolver, Dof};
    /// use section_properties::material::Material;
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut model = BeamModel::new();
    /// model.add_node(BeamNode::new(0, 0.0, 0.0));
    /// model.add_node(BeamNode::new(1, 1.0, 0.0));
    /// model.add_element(BeamElement::new(
    ///     0,
    ///     1,
    ///     Material::new(1.0, 0.3, 1.0, "unit"),
    ///     BeamSection::new(1.0, 1.0),
    /// )?);
    /// model.fix_node(0);
    /// model.add_nodal_force(1, 1, -100.0);
    ///
    /// let mut solver = BeamSolver::from_model(&model)?;
    /// solver.solve_configured()?;
    ///
    /// // tip deflection = -P L^3 / 3EI = -33.333...
    /// let uy = solver.displacement_dof(1, Dof::Uy)?;
    /// assert!((uy + 100.0 / 3.0).abs() < 1e-9);
    /// // identical to the raw-index accessor
    /// assert_eq!(uy, solver.displacement(1, 1)?);
    /// assert!(matches!(solver.displacement_dof(9, Dof::Uy), Err(_)));
    /// # Ok(())
    /// # }
    /// ```
    pub fn displacement_dof(&self, node_idx: usize, dof: Dof) -> Result<f64, FemError> {
        if node_idx >= self.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.model.nodes.len().saturating_sub(1)
            )));
        }
        let idx = self.model.dof_index(node_idx, dof.index());
        if idx < self.u_global.len() {
            Ok(self.u_global[idx])
        } else {
            Ok(0.0)
        }
    }

    /// The full **global** displacement vector (borrowed, not copied).
    ///
    /// Laid out as `[ux0, uy0, rz0, ux1, uy1, rz1, ...]`, i.e. slot
    /// `3*node + dof` with `dof` = `0/1/2` = `ux/uy/rz`
    /// (`3*node_idx + dof`). Before a successful solve every entry is
    /// `0.0`.
    pub fn displacements(&self) -> &[f64] {
        &self.u_global
    }

    /// Coordinates of a node, or `None` if the index is out of range.
    pub fn node_position(&self, node_index: usize) -> Option<section_properties::geometry::Point> {
        self.model.nodes.get(node_index).map(|n| n.point())
    }

    /// End-node indices `(node_i, node_j)` of an element, or `None` if out
    /// of range.
    pub fn element_nodes(&self, element_index: usize) -> Option<(usize, usize)> {
        let el = self.model.elements.get(element_index)?;
        Some((el.node_i, el.node_j))
    }

    /// Compute the global external support reactions.
    ///
    /// `R = K_original · u - f_global`, evaluated on the **unconstrained**
    /// (assembled) system after the full displacement vector has been
    /// reconstructed from static condensation:
    ///
    /// - at a constrained DOF, `R` is the support reaction;
    /// - at a free DOF, `R` is numerically zero.
    ///
    /// Together with the applied loads the reactions satisfy global
    /// equilibrium (`ΣF = 0`, `ΣM = 0`). They are **not** element end forces;
    /// see [`Self::element_end_forces`] for those.
    ///
    /// # Pre-solve behaviour
    ///
    /// Before a successful solve the displacement vector is zero, so this
    /// returns the raw algebraic quantity `K·0 - f = -f` — **not** physical
    /// support reactions. Check [`Self::solver_name`] (`Some(..)` only after a
    /// successful solve), or use [`Self::results`], whose reaction snapshot
    /// uses the same convention.
    pub fn reactions(&self) -> Vec<f64> {
        // R = K_original * u - f_global
        let mut reactions = vec![0.0; self.n_dof];

        // Compute K_original * u using public API
        let mut k_orig = self.k_original.clone();
        k_orig.compress();
        for i in 0..self.n_dof {
            let mut sum = 0.0;
            let row_ptr = k_orig.row_ptr();
            let csr_cols = k_orig.csr_cols();
            let csr_vals = k_orig.csr_vals();
            for idx in row_ptr[i]..row_ptr[i + 1] {
                let j = csr_cols[idx];
                sum += csr_vals[idx] * self.u_global[j];
            }
            reactions[i] = sum - self.f_global[i];
        }

        reactions
    }

    /// Get reaction at a specific DOF
    ///
    /// Raw-index accessor for the **global** reaction at `3*node_idx + dof`
    /// (`0 = ux` → `Fx`, `1 = uy` → `Fy`, `2 = rz` → `Mz`).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `dof` is not 0, 1, or 2.  Previously
    /// `dof >= 3` silently aliased into the following node's DOF slot; this
    /// is now rejected.  Prefer the typed [`Self::reaction_dof`] with [`Dof`]
    /// for compile-time safety.
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds.  Previously
    /// out-of-range node indices silently returned `Ok(0.0)`; this is now
    /// rejected for consistency with [`Self::reaction_dof`].
    ///
    /// Before a successful solve this returns the raw `K·0 - f` value, which
    /// is not a physical support reaction (see [`Self::reactions`]).
    pub fn reaction(&self, node_idx: usize, dof: usize) -> Result<f64, FemError> {
        if dof >= 3 {
            return Err(FemError::InvalidInput(format!(
                "Invalid DOF index: {} (must be 0=Ux, 1=Uy, 2=Rz)",
                dof
            )));
        }
        if node_idx >= self.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.model.nodes.len().saturating_sub(1)
            )));
        }
        let idx = self.model.dof_index(node_idx, dof);
        let reactions = self.reactions();
        Ok(reactions.get(idx).copied().unwrap_or(0.0))
    }

    /// Typed counterpart of [`Self::reaction`]: **global** support reaction of
    /// `dof` at `node_idx`.
    ///
    /// - `Dof::Ux` → translational X reaction;
    /// - `Dof::Uy` → translational Y reaction;
    /// - `Dof::Rz` → rotational reaction about Z (counter-clockwise positive).
    ///
    /// Delegates to the same [`Self::reactions`] vector, so the value is
    /// exactly what [`Self::reaction`] returns for the corresponding raw index.
    /// At a free DOF the value is the equilibrium round-off residual; at a
    /// spring DOF it is the physical spring force `-k·u`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `node_idx` is out of bounds.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use structural_analysis::beam_fem::{BeamElement, BeamModel, BeamNode, BeamSection, BeamSolver, Dof};
    /// use section_properties::material::Material;
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut model = BeamModel::new();
    /// model.add_node(BeamNode::new(0, 0.0, 0.0));
    /// model.add_node(BeamNode::new(1, 1.0, 0.0));
    /// model.add_element(BeamElement::new(
    ///     0,
    ///     1,
    ///     Material::new(1.0, 0.3, 1.0, "unit"),
    ///     BeamSection::new(1.0, 1.0),
    /// )?);
    /// model.fix_node(0);
    /// model.add_nodal_force(1, 1, -100.0);
    ///
    /// let mut solver = BeamSolver::from_model(&model)?;
    /// solver.solve_configured()?;
    ///
    /// // Support reactions: Ry = +P, Rz = +P·L
    /// let ry = solver.reaction_dof(0, Dof::Uy)?;
    /// let rz = solver.reaction_dof(0, Dof::Rz)?;
    /// assert!((ry - 100.0).abs() < 1e-9);
    /// assert!((rz - 100.0).abs() < 1e-9);
    /// assert_eq!(ry, solver.reaction(0, 1)?);
    /// # Ok(())
    /// # }
    /// ```
    pub fn reaction_dof(&self, node_idx: usize, dof: Dof) -> Result<f64, FemError> {
        if node_idx >= self.model.nodes.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid node index: {} (max: {})",
                node_idx,
                self.model.nodes.len().saturating_sub(1)
            )));
        }
        let reactions = self.reactions();
        let idx = self.model.dof_index(node_idx, dof.index());
        if idx < reactions.len() {
            Ok(reactions[idx])
        } else {
            Ok(0.0)
        }
    }

    /// Access the original (unconstrained) global stiffness matrix.
    ///
    /// This is exposed crate-internally for debugging and diagnostics; it is
    /// not part of the public API surface.
    #[allow(dead_code)]
    pub(crate) fn stiffness_matrix(&self) -> &SparseMatrix {
        &self.k_original
    }

    /// Compute element end forces in LOCAL coordinates.
    ///
    /// Returns a vector of 6 forces per element in local coordinates:
    /// `[N_i, V_i, M_i, N_j, V_j, M_j]`, where `N` is axial force, `V` is
    /// transverse shear force, and `M` is bending moment.
    ///
    /// # Sign convention
    ///
    /// These are the forces the ELEMENT applies to its end NODES (reaction
    /// sense), i.e. `f_end = f_equiv - K_local·u_local`. Positive `N` is
    /// tension on the node, positive `V` is upward on the node, and positive
    /// `M` is counter-clockwise on the node.
    ///
    /// Applied moments at nodes are external concentrated loads whose effect is
    /// carried by the displacement field `u` (through the global force vector),
    /// so no separate correction is needed here. Recovered end moments therefore
    /// automatically satisfy nodal moment equilibrium:
    ///
    /// - free-end node with applied moment `M`: `M_element_j + M ≈ 0`;
    /// - internal node with applied moment `M` shared by two elements:
    ///   `M_left_j + M_right_i + M ≈ 0`.
    ///
    /// # Scope: nodal end forces, NOT section internal forces
    ///
    /// This method returns the *element-on-node* nodal equilibrium forces at
    /// `ξ = 0` and `ξ = 1` only. It is **not** a beam-section internal-force
    /// diagram, and the two are not interchangeable when the element carries a
    /// distributed load, an interior point force, or an interior point moment:
    /// the end values here include the consistent-load contributions and say
    /// nothing about `N(x)`, `V(x)`, `M(x)` *inside* the element.
    ///
    /// For the internal resultants at an arbitrary `ξ`, use
    /// [`Self::element_section_forces`], which recovers `N(x)`, `V(x)`, `M(x)`
    /// from equilibrium (including the correct jumps across point loads and
    /// moments). Do not overload this method to mean both.
    ///
    /// # Errors
    ///
    /// Propagates any error from the equivalent point-load recovery
    /// (see `Self::element_equivalent_nodal_forces`); a failed recovery is
    /// never silently replaced by a zero load.
    pub fn element_end_forces(&self) -> Result<Vec<[f64; 6]>, FemError> {
        let mut results = Vec::with_capacity(self.model.elements.len());
        for elem_idx in 0..self.model.elements.len() {
            results.push(self.element_on_node_end_forces_local(elem_idx)?);
        }
        Ok(results)
    }

    /// Local element displacement vector `[u_i, v_i, θ_i, u_j, v_j, θ_j]`.
    ///
    /// Returns the element's nodal displacements transformed from global to
    /// local coordinates (`u_local = T · u_global`).
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `element_idx` is out of bounds.
    fn element_local_displacement(&self, element_idx: usize) -> Result<[f64; 6], FemError> {
        let element = self.model.elements.get(element_idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.model.elements.len().saturating_sub(1)
            ))
        })?;
        let node_i = self.model.nodes[element.node_i].point();
        let node_j = self.model.nodes[element.node_j].point();

        let dof_map = [
            self.model.dof_index(element.node_i, 0), // u_i
            self.model.dof_index(element.node_i, 1), // v_i
            self.model.dof_index(element.node_i, 2), // θ_i
            self.model.dof_index(element.node_j, 0), // u_j
            self.model.dof_index(element.node_j, 1), // v_j
            self.model.dof_index(element.node_j, 2), // θ_j
        ];
        let u_global_elem = [
            self.u_global[dof_map[0]],
            self.u_global[dof_map[1]],
            self.u_global[dof_map[2]],
            self.u_global[dof_map[3]],
            self.u_global[dof_map[4]],
            self.u_global[dof_map[5]],
        ];

        // Transform to local coordinates: u_local = T * u_global.
        let t = element.transformation_matrix(node_i, node_j);
        let mut u_local = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                u_local[i] += t[i][j] * u_global_elem[j];
            }
        }
        Ok(u_local)
    }

    /// Element-on-node end forces in LOCAL coordinates for a single element:
    /// `f_end = f_equiv - K_local · u_local`, ordered
    /// `[N_i, V_i, M_i, N_j, V_j, M_j]`.
    ///
    /// This is the single-element recovery used by
    /// [`BeamAnalysisResult::element_end_forces`] and
    /// [`crate::frame::FrameAnalysisResult::member_end_forces`]. It is O(1) in the number of
    /// elements (it scans only the loads on this element, not all elements).
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `element_idx` is out of bounds.
    /// Propagates errors from `Self::element_local_displacement` and
    /// `Self::element_equivalent_nodal_forces`.
    pub fn element_on_node_end_forces_local(
        &self,
        element_idx: usize,
    ) -> Result<[f64; 6], FemError> {
        let element = self.model.elements.get(element_idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.model.elements.len().saturating_sub(1)
            ))
        })?;
        let node_i = self.model.nodes[element.node_i].point();
        let node_j = self.model.nodes[element.node_j].point();

        let u_local = self.element_local_displacement(element_idx)?;

        // Internal nodal force: f_stiffness = K_local * u_local.
        let k_local = element.local_stiffness(node_i, node_j);

        // Equivalent nodal forces from distributed and point loads on this
        // element. Applied moments at nodes are external concentrated loads,
        // excluded from the equivalent element loads.
        let f_equiv = Self::element_equivalent_nodal_forces(
            &self.model,
            element_idx,
            element,
            node_i,
            node_j,
        )?;

        // For end-released elements, the released local DOFs (member-end
        // rotations) differ from the nodal rotations in u_local. Recover the
        // actual member-end displacements via the condensation condition
        // u_r = K_rr⁻¹ (f_r − K_rc · u_c), then compute f_stiffness with the
        // *original* K_local so the released end moment is exactly zero.
        let u_local_full = element.released_local_displacement(u_local, f_equiv, &k_local);

        let mut f_stiffness = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                f_stiffness[i] += k_local[i][j] * u_local_full[j];
            }
        }

        // Element-on-node end forces: f_end = f_equiv - f_stiffness.
        let mut end_forces = [0.0; 6];
        for i in 0..6 {
            end_forces[i] = f_equiv[i] - f_stiffness[i];
        }
        Ok(end_forces)
    }

    /// Compute equivalent nodal forces (in LOCAL coordinates) for an element
    /// from DISTRIBUTED and POINT loads (NOT including applied moments at
    /// nodes, which are external concentrated loads handled in the global
    /// force vector).
    ///
    /// Returns `[N_i, V_i, M_i, N_j, V_j, M_j]` in local coordinates.
    ///
    /// # Errors
    ///
    /// Propagates any error from [`BeamElement::consistent_nodal_load_point`]
    /// (for example a zero-length element). Point-load positions are validated
    /// when the load is added via [`BeamModel::add_point_load`], so in normal
    /// use this succeeds; the error path exists so that a failed equivalent-load
    /// computation can never be silently turned into a zero load.
    fn element_equivalent_nodal_forces(
        model: &BeamModel,
        elem_idx: usize,
        element: &BeamElement,
        node_i: Point,
        node_j: Point,
    ) -> Result<[f64; 6], FemError> {
        let mut f_equiv = [0.0; 6];

        // Distributed loads on this element.
        for dl in &model.distributed_loads {
            if dl.element_idx == elem_idx {
                let f_local = element.consistent_nodal_load_trapezoidal(
                    node_i, node_j, dl.qx, dl.qx_end, dl.qy, dl.qy_end,
                )?;
                for i in 0..6 {
                    f_equiv[i] += f_local[i];
                }
            }
        }

        // Point loads on this element.
        for pl in &model.point_loads {
            if pl.element_idx == elem_idx {
                let f_local = element.consistent_nodal_load_point(
                    node_i,
                    node_j,
                    pl.position,
                    pl.fx,
                    pl.fy,
                    pl.mz,
                )?;
                for i in 0..6 {
                    f_equiv[i] += f_local[i];
                }
            }
        }

        // Temperature loads on this element.
        for tl in &model.temperature_loads {
            if tl.element_idx == elem_idx {
                let e = element.material.youngs_modulus;
                let alpha = element.material.thermal_expansion;
                let area = element.section.area;
                let inertia = element.section.second_moment;
                let n_th = e * area * alpha * tl.delta_t;
                let m_th = e * inertia * alpha * tl.grad_y;
                let f_local = [-n_th, 0.0, -m_th, n_th, 0.0, m_th];
                for i in 0..6 {
                    f_equiv[i] += f_local[i];
                }
            }
        }

        Ok(f_equiv)
    }

    /// Compute element end forces in GLOBAL coordinates
    ///
    /// Returns a vector of 6 forces per element in global coordinates:
    /// [Fx_i, Fy_i, Mz_i, Fx_j, Fy_j, Mz_j]
    ///
    /// # Errors
    ///
    /// Propagates any error from [`Self::element_end_forces`].
    pub fn element_end_forces_global(&self) -> Result<Vec<[f64; 6]>, FemError> {
        let local_forces = self.element_end_forces()?;
        let mut results = Vec::new();

        for (idx, forces) in local_forces.iter().enumerate() {
            let element = &self.model.elements[idx];
            let node_i = self.model.nodes[element.node_i].point();
            let node_j = self.model.nodes[element.node_j].point();

            let T = element.transformation_matrix(node_i, node_j);

            // Transform local forces to global: f_global = T^T * f_local
            let mut f_global_elem = [0.0; 6];
            for i in 0..6 {
                for j in 0..6 {
                    f_global_elem[i] += T[j][i] * forces[j];
                }
            }

            results.push(f_global_elem);
        }

        Ok(results)
    }

    /// Element-on-node end forces in GLOBAL coordinates for a single element:
    /// `f_global = Tᵀ · f_local`, ordered `[Fx_i, Fy_i, Mz_i, Fx_j, Fy_j, Mz_j]`.
    ///
    /// This is the single-element version of [`Self::element_end_forces_global`],
    /// used by [`crate::frame::FrameAnalysisResult::member_end_forces_global`]. It is O(1) in
    /// the number of elements.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `element_idx` is out of bounds.
    pub fn element_on_node_end_forces_global(
        &self,
        element_idx: usize,
    ) -> Result<[f64; 6], FemError> {
        let local = self.element_on_node_end_forces_local(element_idx)?;
        let element = self.model.elements.get(element_idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.model.elements.len().saturating_sub(1)
            ))
        })?;
        let node_i = self.model.nodes[element.node_i].point();
        let node_j = self.model.nodes[element.node_j].point();
        let T = element.transformation_matrix(node_i, node_j);
        let mut f_global = [0.0; 6];
        for i in 0..6 {
            for j in 0..6 {
                f_global[i] += T[j][i] * local[j];
            }
        }
        Ok(f_global)
    }

    /// Compute the internal section forces `N`, `V`, `M` at normalized position
    /// `xi` along element `element_idx`, in LOCAL coordinates.
    ///
    /// `xi = 0` at `node_i` and `xi = 1` at `node_j`; the physical position is
    /// `x = xi · L`.
    ///
    /// # What this returns
    ///
    /// True beam-section internal resultants at the cut (see [`SectionForces`]
    /// for the sign convention):
    /// - `axial` (`N`): tension positive,
    /// - `shear` (`V`): satisfies `d(moment)/dx = shear`,
    /// - `moment` (`M`): sagging positive.
    ///
    /// These are beam-LOCAL quantities (not transformed to global axes). They
    /// are deliberately distinct from [`Self::element_end_forces`], which
    /// returns the element-on-node *nodal equilibrium* forces at the two ends
    /// only.
    ///
    /// # Method (equilibrium recovery)
    ///
    /// The result is obtained by enforcing equilibrium of the element segment
    /// `[0, x]` using the recovered i-end element-on-node force and the actual
    /// distributed / point loads — **not** by linearly interpolating the end
    /// forces. With the local axes of this module (+x from `node_i` to
    /// `node_j`, +y transverse with upward load `qy > 0`, `θ` CCW) and the
    /// i-end force `f_i = [N_i, V_i, M_i]` from [`Self::element_end_forces`]:
    ///
    /// ```text
    /// N(x) = N_i - qx·x - Σ_{x_p < x} fx_p
    /// V(x) = -V_i + qy·x + Σ_{x_p < x} fy_p
    /// M(x) = M_i - x·V_i + qy·x²/2 - Σ_{x_p < x} [(x_p - x)·fy_p + mz_p]
    /// ```
    ///
    /// This is the equilibrium-consistent extension of the Euler–Bernoulli
    /// relations: for an element with no span load (no distributed load and no
    /// interior point load) it reduces to the classical `N = E·A·du/dx` and
    /// `M = E·I·v''` implied by the element's cubic Hermite field, while
    /// additionally satisfying
    ///
    /// ```text
    /// dN/dx = -qx
    /// dV/dx =  qy          (qy = upward load intensity; = -q_down)
    /// dM/dx =  V
    /// ```
    ///
    /// and reproducing the correct jumps at interior point forces / moments.
    /// For statically determinate loadings the section forces are exact.
    ///
    /// # Discontinuities (point loads inside the element)
    ///
    /// A load at `x_p = xi_p · L` introduces a jump with this convention:
    ///
    /// ```text
    /// N(xi_p⁺) - N(xi_p⁻) = -fx_p
    /// V(xi_p⁺) - V(xi_p⁻) = +fy_p
    /// M(xi_p⁺) - M(xi_p⁻) = -mz_p
    /// ```
    ///
    /// Evaluating exactly at `xi = xi_p` returns the **left limit**
    /// (`x -> xi_p⁻`): loads located strictly before `xi` are included and a
    /// load exactly at `xi` is excluded. Evaluate at `xi_p ± ε` (or on the
    /// adjacent elements) to obtain the right-hand value.
    ///
    /// # Relation to element end forces
    ///
    /// At the element ends the section forces agree with
    /// [`Self::element_end_forces`] up to the sign factors of the
    /// internal-force convention:
    ///
    /// ```text
    /// xi = 0:  N = +N_i,  V = -V_i,  M = +M_i
    /// xi = 1:  N = -N_j,  V = +V_j,  M = -M_j
    /// ```
    ///
    /// # Nodal applied moments vs. interior point moments
    ///
    /// Two different moment-load mechanisms exist and must not be conflated:
    ///
    /// - [`BeamModel::add_point_load`] / [`BeamModel::add_point_moment`] stores
    ///   a moment *inside* an element (`0 < xi_p < 1`). It is a span load and
    ///   produces the interior jump `M(xi_p⁺) - M(xi_p⁻) = -mz_p` above.
    /// - [`BeamModel::add_applied_moment`] stores a concentrated moment at a
    ///   *mesh node*. It is **not** a span load: it enters the global force
    ///   vector (the θ DOF) and is therefore already carried by the
    ///   element-on-node end forces from which this recovery is built, so no
    ///   separate term is added here. (Adding one would double-count it.)
    ///
    /// For an internal node shared by elements `e` and `e+1` carrying an
    /// applied nodal moment `M_ext`, the recovered section moments on the two
    /// sides satisfy the nodal moment equilibrium
    ///
    /// ```text
    /// M(e+1, xi=0) - M(e, xi=1) + M_ext = 0
    /// ```
    ///
    /// which is the section-force form of the element-on-node end-force
    /// equilibrium `M_j(e) + M_i(e+1) + M_ext = 0` under the boundary relations
    /// above. Equivalently, the internal moment jumps by `-M_ext` across the
    /// node — the same sign as an interior point moment of equal value. A nodal
    /// moment applied at a free end yields a constant `+M_ext` along the
    /// element.
    ///
    /// ## Internal-node limits
    ///
    /// The "exact evaluation returns the left limit" rule applies to interior
    /// point loads with `0 < xi_p < 1`. A nodal applied moment is not evaluated
    /// from within one element; the meaningful statement is the two-sided
    /// equilibrium relation above between `element_section_forces(e, 1.0)` and
    /// `element_section_forces(e+1, 0.0)`.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `element_idx` is out of bounds,
    /// if `xi` is outside `[0, 1]`, or if the element has zero length.
    pub fn element_section_forces(
        &self,
        element_idx: usize,
        xi: f64,
    ) -> Result<SectionForces, FemError> {
        let element = self.model.elements.get(element_idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_idx,
                self.model.elements.len().saturating_sub(1)
            ))
        })?;
        if !(0.0..=1.0).contains(&xi) {
            return Err(FemError::InvalidInput(format!(
                "Section position xi must be in [0, 1], got {}",
                xi
            )));
        }
        let node_i = self.model.nodes[element.node_i].point();
        let node_j = self.model.nodes[element.node_j].point();
        let length = element.length(node_i, node_j);
        if length <= 0.0 {
            return Err(FemError::InvalidInput(
                "Beam element has zero or negative length for section-force recovery".to_string(),
            ));
        }

        let x = xi * length;

        // Anchor at the i-end element-on-node force (LOCAL): [N_i, V_i, M_i, ...].
        let f_end = self.element_on_node_end_forces_local(element_idx)?;
        let n_i = f_end[0];
        let v_i = f_end[1];
        let m_i = f_end[2];

        // Distributed load on this element (LOCAL), summed if repeated.
        // Trapezoidal: qx/qy at start, qx_end/qy_end at end.
        let mut qx = 0.0;
        let mut qy = 0.0;
        let mut qx_end = 0.0;
        let mut qy_end = 0.0;
        for dl in &self.model.distributed_loads {
            if dl.element_idx == element_idx {
                qx += dl.qx;
                qy += dl.qy;
                qx_end += dl.qx_end;
                qy_end += dl.qy_end;
            }
        }

        // Point loads strictly to the left of x (left-limit convention).
        let mut sum_fx = 0.0;
        let mut sum_fy = 0.0;
        let mut sum_moment = 0.0;
        for pl in &self.model.point_loads {
            if pl.element_idx != element_idx {
                continue;
            }
            let x_p = pl.position * length;
            if x_p < x {
                sum_fx += pl.fx;
                sum_fy += pl.fy;
                sum_moment += (x_p - x) * pl.fy + pl.mz;
            }
        }

        // Trapezoidal section force recovery:
        // N(x) = N_i - qx*x - (qx_end - qx)*x²/(2L)
        // V(x) = -V_i + qy*x + (qy_end - qy)*x²/(2L)
        // M(x) = M_i - x*V_i + qy*x²/2 + (qy_end - qy)*x³/(6L)
        let dqx = qx_end - qx;
        let dqy = qy_end - qy;
        let axial = n_i - qx * x - dqx * x * x / (2.0 * length) - sum_fx;
        let shear = -v_i + qy * x + dqy * x * x / (2.0 * length) + sum_fy;
        let moment =
            m_i - x * v_i + 0.5 * qy * x * x + dqy * x * x * x / (6.0 * length) - sum_moment;

        Ok(SectionForces::new(axial, shear, moment))
    }

    /// Beam arclength from the start of element 0 to the start (`xi = 0`) of
    /// `element_index`, accumulated in model order.
    ///
    /// Private helper shared by the sampling APIs. `element_index` is assumed
    /// already validated; indices `>= elements.len()` simply sum all elements.
    fn element_start_distance(&self, element_index: usize) -> f64 {
        self.model
            .elements
            .iter()
            .take(element_index)
            .map(|e| {
                let ni = self.model.nodes[e.node_i].point();
                let nj = self.model.nodes[e.node_j].point();
                e.length(ni, nj)
            })
            .sum()
    }

    /// Sample the internal-force diagram of a single element at `n` uniformly
    /// spaced points, including both endpoints.
    ///
    /// Samples `xi = k / (n - 1)` for `k = 0..=n-1` (i.e. `k = 0, 1, …, n-1`),
    /// so `xi = 0` and `xi = 1` are always included. Each sample delegates to
    /// [`Self::element_section_forces`] — the N/V/M values are **not**
    /// interpolated or recomputed here.
    ///
    /// # Arguments
    ///
    /// - `element_index`: element index in `BeamModel::elements` order.
    /// - `n`: number of samples, must be `>= 2`.
    ///
    /// The returned samples carry the global beam arclength `x` (see
    /// [`BeamForceSample`]), measured from the start of element 0, so a sample
    /// on element `e` starts at `Σ_{k < e} length(k)`.
    ///
    /// # Discontinuities
    ///
    /// If a uniform `xi` lands exactly on an interior point load, the value is
    /// the existing **left-limit** result of
    /// [`Self::element_section_forces`]. No epsilon sampling is applied.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `n < 2`, if `element_index` is out
    /// of bounds, or if the element has zero length.
    pub fn sample_element_forces(
        &self,
        element_index: usize,
        n: usize,
    ) -> Result<Vec<BeamForceSample>, FemError> {
        if n < 2 {
            return Err(FemError::InvalidInput(format!(
                "Number of samples n must be >= 2, got {}",
                n
            )));
        }
        if element_index >= self.model.elements.len() {
            return Err(FemError::InvalidInput(format!(
                "Invalid element index: {} (max: {})",
                element_index,
                self.model.elements.len().saturating_sub(1)
            )));
        }

        let element = &self.model.elements[element_index];
        let node_i = self.model.nodes[element.node_i].point();
        let node_j = self.model.nodes[element.node_j].point();
        let length = element.length(node_i, node_j);
        let start = self.element_start_distance(element_index);

        let mut samples = Vec::with_capacity(n);
        for k in 0..n {
            let xi = k as f64 / (n - 1) as f64;
            // Delegates to the authoritative recovery (also validates a
            // zero-length element via its existing error path).
            let section_forces = self.element_section_forces(element_index, xi)?;
            samples.push(BeamForceSample {
                element_index,
                xi,
                x: start + xi * length,
                section_forces,
            });
        }
        Ok(samples)
    }

    /// Sample the internal-force diagram of the whole beam at `n_per_element`
    /// uniformly spaced points per element.
    ///
    /// Elements are traversed in `BeamModel::elements` order. Global `x` is the
    /// physical beam arclength accumulated over the true element lengths (equal
    /// lengths are NOT assumed):
    /// `x = Σ_{k < e} length(k) + xi · length(e)`.
    ///
    /// # Shared boundaries are duplicated on purpose
    ///
    /// The last sample of element `e` (`xi = 1`) and the first sample of
    /// element `e+1` (`xi = 0`) share the same `x`. Both are returned:
    ///
    /// - when the internal force is continuous, the two values agree;
    /// - at a point force / moment discontinuity they differ and represent the
    ///   two one-sided limits.
    ///
    /// Duplicate `x` coordinates are **never** deduplicated — doing so would
    /// destroy discontinuities for a future plotting layer.
    ///
    /// # Errors
    ///
    /// Returns [`FemError::InvalidInput`] if `n_per_element < 2`, or for any
    /// per-element error from [`Self::sample_element_forces`].
    pub fn sample_beam_forces(
        &self,
        n_per_element: usize,
    ) -> Result<Vec<BeamForceSample>, FemError> {
        if n_per_element < 2 {
            return Err(FemError::InvalidInput(format!(
                "Number of samples per element must be >= 2, got {}",
                n_per_element
            )));
        }
        let mut samples = Vec::with_capacity(n_per_element * self.model.elements.len());
        for element_index in 0..self.model.elements.len() {
            samples.extend(self.sample_element_forces(element_index, n_per_element)?);
        }
        Ok(samples)
    }

    /// Sample the whole beam and wrap the result in a [`BeamForceDiagram`].
    ///
    /// Equivalent to [`Self::sample_beam_forces`] plus a container. No
    /// interpolation is performed.
    ///
    /// # Errors
    ///
    /// Same as [`Self::sample_beam_forces`].
    pub fn beam_force_diagram(&self, n_per_element: usize) -> Result<BeamForceDiagram, FemError> {
        Ok(BeamForceDiagram::new(
            self.sample_beam_forces(n_per_element)?,
        ))
    }

    /// Build a unified, read-only [`BeamAnalysisResult`] view of this solver.
    ///
    /// This does **not** run the solver: it is a cheap, infallible view over the
    /// current displacement state. The reaction
    /// vector is snapshotted once here; everything else is delegated lazily to
    /// the solver.
    pub fn results(&self) -> BeamAnalysisResult<'_> {
        BeamAnalysisResult {
            solver: self,
            reactions: self.reactions(),
        }
    }
}

/// Errors returned by beam and frame FEM operations.
///
/// Variants fall into three groups:
///
/// - **Model/validation** — [`InvalidModel`](Self::InvalidModel),
///   [`InvalidNode`](Self::InvalidNode), [`InvalidMember`](Self::InvalidMember),
///   [`ZeroLengthMember`](Self::ZeroLengthMember),
///   [`DuplicateMember`](Self::DuplicateMember),
///   [`OrphanNode`](Self::OrphanNode),
///   [`DisconnectedStructure`](Self::DisconnectedStructure):
///   the model is structurally invalid and cannot be solved.
/// - **Input** — [`InvalidInput`](Self::InvalidInput): a parameter value is
///   non-finite or out of the valid range.
/// - **Solver** — [`SolverError`](Self::SolverError): the linear solver
///   failed (singular matrix, non-convergence, etc.). Use
///   [`Self::solver_error`] to extract the structured [`SolverError`].
/// - **Constraint conflict** —
///   [`ConflictingPrescribedDisplacement`](Self::ConflictingPrescribedDisplacement):
///   the same DOF was given two different prescribed values.
#[derive(Debug, Clone, thiserror::Error)]
pub enum FemError {
    /// The model is structurally invalid (e.g. no nodes, bad connectivity).
    #[error("Invalid model: {0}")]
    InvalidModel(String),
    /// The linear solver failed.
    #[error("Solver error: {message}")]
    SolverError {
        /// The structured solver error that caused the failure.
        source: SolverError,
        /// Human-readable message, potentially including structural diagnosis.
        message: String,
    },
    /// A parameter value is invalid (non-finite, out of range, etc.).
    #[error("Invalid input: {0}")]
    InvalidInput(String),
    // ---- frame-level structural diagnostics (see `crate::frame`) ----------
    /// A [`NodeHandle`](crate::frame::NodeHandle) does not refer to a valid node.
    #[error("Invalid node: {0}")]
    InvalidNode(String),
    /// A [`MemberHandle`](crate::frame::MemberHandle) does not refer to a valid member.
    #[error("Invalid member: {0}")]
    InvalidMember(String),
    /// A member has zero length (both endpoints coincide).
    #[error("Zero-length member: {0}")]
    ZeroLengthMember(String),
    /// A duplicate member connects the same node pair as an existing one.
    #[error("Duplicate member: {0}")]
    DuplicateMember(String),
    /// A node is not connected to any member.
    #[error("Orphan node: {0}")]
    OrphanNode(String),
    /// The structure has multiple disconnected components.
    #[error("Disconnected structure: {0}")]
    DisconnectedStructure(String),
    /// The same DOF was prescribed two different displacement values.
    #[error(
        "Conflicting prescribed displacement at node {node_idx}, DOF {dof}: \
             first value {first_value}, conflicting value {conflicting_value}"
    )]
    ConflictingPrescribedDisplacement {
        /// Node index of the conflicting DOF.
        node_idx: usize,
        /// DOF index (0 = ux, 1 = uy, 2 = rz).
        dof: usize,
        /// The first prescribed value.
        first_value: f64,
        /// The conflicting prescribed value.
        conflicting_value: f64,
    },
}

impl FemError {
    /// Return the structured [`SolverError`] if this is a `SolverError` variant.
    pub fn solver_error(&self) -> Option<&SolverError> {
        match self {
            FemError::SolverError { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl From<SolverError> for FemError {
    fn from(e: SolverError) -> Self {
        FemError::SolverError {
            message: e.to_string(),
            source: e,
        }
    }
}

/// Closed-form analytical solutions for simple beam configurations.
///
/// Provided for verification and quick estimates — not used by the FEM solver.
pub struct BeamAnalysis;

impl BeamAnalysis {
    /// Analyze a cantilever beam with tip load
    pub fn cantilever_tip_load(L: f64, E: f64, _A: f64, I: f64, P: f64) -> (f64, f64, f64) {
        // Analytical solutions for cantilever with tip load P at free end
        // Fixed at x=0, load P downward (transverse) at x=L
        let u_tip = 0.0; // No axial displacement for transverse load
        let v_tip = P * L.powi(3) / (3.0 * E * I); // Transverse deflection
        let theta_tip = P * L.powi(2) / (2.0 * E * I); // Rotation

        (u_tip, v_tip, theta_tip)
    }

    /// Analyze a simply supported beam with central point load
    pub fn simply_supported_central_load(L: f64, E: f64, I: f64, P: f64) -> (f64, f64) {
        // Central deflection and rotation at support
        let v_mid = P * L.powi(3) / (48.0 * E * I);
        let theta_support = P * L.powi(2) / (16.0 * E * I);
        (v_mid, theta_support)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use section_properties::material::Material;

    #[test]
    fn test_beam_section_creation() {
        let sec = BeamSection::new(1.0, 1.0);
        assert_eq!(sec.area, 1.0);
        assert_eq!(sec.second_moment, 1.0);

        let rect = BeamSection::rectangle(0.1, 0.2);
        assert!((rect.area - 0.02).abs() < 1e-10);
        assert!((rect.second_moment - 0.1 * 0.2_f64.powi(3) / 12.0).abs() < 1e-10);

        let circ = BeamSection::circle(0.05);
        assert!((circ.area - std::f64::consts::PI * 0.0025).abs() < 1e-10);
    }

    #[test]
    fn test_local_stiffness() {
        let material = Material::new(200e9, 0.3, 7850.0, "Steel");
        let section = BeamSection::new(0.01, 8.333e-6);
        let element = BeamElement::new(0, 1, material, section).unwrap();

        let node_i = Point::new(0.0, 0.0);
        let node_j = Point::new(1.0, 0.0);

        let k = element.local_stiffness(node_i, node_j);

        // Check symmetry
        for i in 0..6 {
            for j in 0..6 {
                assert!(
                    (k[i][j] - k[j][i]).abs() < 1e-10,
                    "Matrix not symmetric at ({},{})",
                    i,
                    j
                );
            }
        }

        // Check axial terms
        let E: f64 = 200e9;
        let A: f64 = 0.01;
        let L: f64 = 1.0;
        let EA_L = E * A / L;
        assert!((k[0][0] - EA_L).abs() < 1e-6);
        assert!((k[0][3] + EA_L).abs() < 1e-6);
        assert!((k[3][3] - EA_L).abs() < 1e-6);

        // Check bending terms
        let I: f64 = 8.333e-6;
        let EI_L3 = E * I / L.powi(3);
        let EI_L2 = E * I / L.powi(2);
        let EI_L = E * I / L;

        assert!((k[1][1] - 12.0 * EI_L3).abs() < 1e-6);
        assert!((k[1][2] - 6.0 * EI_L2).abs() < 1e-6);
        assert!((k[2][2] - 4.0 * EI_L).abs() < 1e-6);
        assert!((k[4][4] - 12.0 * EI_L3).abs() < 1e-6);
        assert!((k[5][5] - 4.0 * EI_L).abs() < 1e-6);
    }

    #[test]
    fn test_transformation_matrix() {
        let material = Material::new(200e9, 0.3, 7850.0, "Steel");
        let section = BeamSection::new(0.01, 8.333e-6);
        let element = BeamElement::new(0, 1, material, section).unwrap();

        // Horizontal beam
        let node_i = Point::new(0.0, 0.0);
        let node_j = Point::new(1.0, 0.0);
        let T = element.transformation_matrix(node_i, node_j);

        // For horizontal beam: c=1, s=0
        assert!((T[0][0] - 1.0).abs() < 1e-10);
        assert!((T[1][1] - 1.0).abs() < 1e-10);
        assert!((T[2][2] - 1.0).abs() < 1e-10);
        assert!((T[3][3] - 1.0).abs() < 1e-10);
        assert!((T[4][4] - 1.0).abs() < 1e-10);
        assert!((T[5][5] - 1.0).abs() < 1e-10);

        // Vertical beam
        let node_i = Point::new(0.0, 0.0);
        let node_j = Point::new(0.0, 1.0);
        let T = element.transformation_matrix(node_i, node_j);

        // For vertical beam: c=0, s=1
        assert!((T[0][0] - 0.0).abs() < 1e-10); // c
        assert!((T[0][1] - 1.0).abs() < 1e-10); // s
        assert!((T[1][0] - -1.0).abs() < 1e-10); // -s
        assert!((T[1][1] - 0.0).abs() < 1e-10); // c
    }

    #[test]
    fn test_global_stiffness_horizontal() {
        let material = Material::new(200e9, 0.3, 7850.0, "Steel");
        let section = BeamSection::new(0.01, 8.333e-6);
        let element = BeamElement::new(0, 1, material, section).unwrap();

        let node_i = Point::new(0.0, 0.0);
        let node_j = Point::new(1.0, 0.0);

        let k_global = element.global_stiffness(node_i, node_j);
        let k_local = element.local_stiffness(node_i, node_j);

        // For horizontal beam, global should equal local
        for i in 0..6 {
            for j in 0..6 {
                assert!((k_global[i][j] - k_local[i][j]).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn test_global_stiffness_vertical() {
        let material = Material::new(200e9, 0.3, 7850.0, "Steel");
        let section = BeamSection::new(0.01, 8.333e-6);
        let element = BeamElement::new(0, 1, material, section).unwrap();

        let node_i = Point::new(0.0, 0.0);
        let node_j = Point::new(0.0, 1.0);

        let k_global = element.global_stiffness(node_i, node_j);

        // Check symmetry
        for i in 0..6 {
            for j in 0..6 {
                assert!((k_global[i][j] - k_global[j][i]).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn test_cantilever_analytical() {
        let L = 1.0;
        let E = 200e9;
        let A = 0.01;
        let I = 8.333e-6;
        let P = 1000.0;

        let (u_tip, v_tip, theta_tip) = BeamAnalysis::cantilever_tip_load(L, E, A, I, P);

        // For tip load P downward: axial = 0, v = PL³/3EI, θ = PL²/2EI
        let expected_v = P * L.powi(3) / (3.0 * E * I);
        let expected_theta = P * L.powi(2) / (2.0 * E * I);

        assert!((v_tip - expected_v).abs() < 1e-10);
        assert!((theta_tip - expected_theta).abs() < 1e-10);
        assert!(u_tip.abs() < 1e-10); // No axial load in this case
    }

    #[test]
    fn test_beam_model() {
        let mut model = BeamModel::new();

        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));

        let material = Material::new(200e9, 0.3, 7850.0, "Steel");
        let section = BeamSection::new(0.01, 8.333e-6);
        model.add_element(BeamElement::new(0, 1, material, section).unwrap());

        model.fix_node(0);
        model.add_nodal_force(1, 1, -1000.0); // Downward force at tip

        assert_eq!(model.n_dof(), 6);
        assert_eq!(model.dof_index(0, 0), 0);
        assert_eq!(model.dof_index(0, 1), 1);
        assert_eq!(model.dof_index(0, 2), 2);
        assert_eq!(model.dof_index(1, 0), 3);
        assert_eq!(model.dof_index(1, 1), 4);
        assert_eq!(model.dof_index(1, 2), 5);
    }

    #[test]
    fn p1_02_reproduce_conflicting_prescribed_displacement() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_fix_dof(0, 1, 0.0).unwrap();
        let result = model.try_fix_dof(0, 1, 0.01);
        match result {
            Ok(()) => {
                panic!("P1-02 NOT fixed: conflicting prescribed displacement silently accepted")
            }
            Err(e) => println!("P1-02 confirmed: got Err = {:?}", e),
        }
    }

    #[test]
    fn p1_02_same_prescribed_value_is_idempotent() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_fix_dof(0, 1, 0.005).unwrap();
        model.try_fix_dof(0, 1, 0.005).unwrap();
        assert_eq!(model.fixed_dofs.len(), 1);
    }

    #[test]
    fn p1_02_different_dofs_are_independent() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_fix_dof(0, 0, 0.0).unwrap();
        model.try_fix_dof(0, 1, 0.01).unwrap();
        model.try_fix_dof(0, 2, 0.02).unwrap();
    }

    #[test]
    fn p1_02_different_nodes_are_independent() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_fix_dof(0, 0, 0.0).unwrap();
        model.try_fix_dof(1, 0, 0.01).unwrap();
    }

    #[test]
    fn p1_02_override_after_fix_allows_settlement() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_fix_node(0).unwrap();
        model.try_override_dof(0, 1, -0.005).unwrap();
        assert_eq!(model.fixed_dofs.len(), 3);
        let uy = model
            .fixed_dofs
            .iter()
            .find(|&&(n, d, _)| n == 0 && d == 1)
            .map(|&(_, _, v)| v)
            .unwrap();
        assert_eq!(uy, -0.005);
    }

    #[test]
    fn p1_02_override_replaces_existing_value() {
        let mut model = BeamModel::new();
        model.add_node(BeamNode::new(0, 0.0, 0.0));
        model.add_node(BeamNode::new(1, 1.0, 0.0));
        model.try_override_dof(0, 1, 0.01).unwrap();
        model.try_override_dof(0, 1, 0.02).unwrap();
        assert_eq!(model.fixed_dofs.len(), 1);
        assert_eq!(model.fixed_dofs[0].2, 0.02);
    }
}
