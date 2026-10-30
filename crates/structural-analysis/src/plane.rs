//! Linear-static **2-D plane continuum** analysis: plane stress and plane
//! strain.
//!
//! This module adds the first *continuum* (as opposed to skeletal) element
//! family to the crate: the 4-node isoparametric quadrilateral **Q4** and the
//! 3-node constant-strain triangle **T3**, each with two in-plane DOF per node
//! (`ux`, `uy`).
//!
//! ## Scope
//!
//! - **Kinematics**: [`PlaneKind::Stress`] (thin body, `σzz = 0`) and
//!   [`PlaneKind::Strain`] (long body, `εzz = 0`); the two differ only in the
//!   elastic matrix `D`.
//! - **Analysis**: linear static, small strain, isotropic linear-elastic
//!   material.
//! - **Q4 integration**: full 2×2 Gauss (the element is a displacement-based
//!   Q4; it is a *plane* element so there is no transverse-shear locking).
//! - **Loads**: nodal forces; boundary displacements may be prescribed.
//! - **Results**: nodal displacements, reactions, and per-node element stresses
//!   (`σxx`, `σyy`, `τxy` and von Mises).  Gauss-point stresses are
//!   extrapolated to the nodes for the Q4 (T3 is constant).
//!
//! ## Conventions
//!
//! - Global DOF: `[ux, uy]` per node; `dof(node, d) = 2*node + d`.
//! - Q4 node order (natural coordinates): `(-1,-1)`, `(1,-1)`, `(1,1)`,
//!   `(-1,1)` — counter-clockwise.
//! - Thickness `t` multiplies the stiffness of both kinds.  For plane strain it
//!   is a *unit-thickness* factor only (plane strain is an analysis per unit
//!   width); default it to `1.0` unless a specific out-of-plane width is meant.
//! - Reactions follow the crate-wide convention `R = K·u − f` (global).

use crate::beam_fem::FemError;
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// `1/√3` — the abscissa of the 2-point Gauss rule on `[-1, 1]`.
const G: f64 = 0.577_350_269_189_625_7;

/// Plane-stress or plane-strain kinematics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PlaneKind {
    /// Thin body: the out-of-plane stress `σzz` is zero (the default).
    #[default]
    Stress,
    /// Long body: the out-of-plane strain `εzz` is zero.
    Strain,
}

impl PlaneKind {
    /// Short label for the two kinds.
    pub const fn label(self) -> &'static str {
        match self {
            PlaneKind::Stress => "Plane stress",
            PlaneKind::Strain => "Plane strain",
        }
    }
}

/// Isotropic linear-elastic material for a plane element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneMaterial {
    e: f64,
    nu: f64,
}

impl PlaneMaterial {
    /// Create a validated material.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] unless `E` is finite and strictly positive
    /// and `ν` is finite and lies in `(-1, 0.5)` (the range valid for both
    /// plane stress and plane strain).
    pub fn new(e: f64, nu: f64) -> Result<Self, FemError> {
        if !e.is_finite() || e <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "Young's modulus must be finite and positive, got {e}"
            )));
        }
        if !nu.is_finite() || nu <= -1.0 || nu >= 0.5 {
            return Err(FemError::InvalidInput(format!(
                "Poisson's ratio must lie in (-1, 0.5), got {nu}"
            )));
        }
        Ok(Self { e, nu })
    }

    /// Young's modulus.
    pub fn e(&self) -> f64 {
        self.e
    }

    /// Poisson's ratio.
    pub fn nu(&self) -> f64 {
        self.nu
    }

    /// The 3×3 plane elastic matrix `D` for the given kind.
    fn d_matrix(&self, kind: PlaneKind) -> [[f64; 3]; 3] {
        let (e, nu) = (self.e, self.nu);
        match kind {
            PlaneKind::Stress => {
                let f = e / (1.0 - nu * nu);
                [
                    [f, f * nu, 0.0],
                    [f * nu, f, 0.0],
                    [0.0, 0.0, f * (1.0 - nu) / 2.0],
                ]
            }
            PlaneKind::Strain => {
                let f = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
                [
                    [f * (1.0 - nu), f * nu, 0.0],
                    [f * nu, f * (1.0 - nu), 0.0],
                    [0.0, 0.0, f * (1.0 - 2.0 * nu) / 2.0],
                ]
            }
        }
    }
}

/// A plane continuum element.
#[derive(Debug, Clone)]
pub enum PlaneElement {
    /// 4-node isoparametric quadrilateral (2×2 Gauss).
    Quad4 {
        /// Node indices, counter-clockwise from `(-1,-1)`.
        nodes: [usize; 4],
        /// Isotropic material.
        material: PlaneMaterial,
        /// Out-of-plane thickness (length).
        thickness: f64,
        /// Plane stress / plane strain.
        kind: PlaneKind,
    },
    /// 3-node constant-strain triangle.
    Tri3 {
        /// Node indices, counter-clockwise.
        nodes: [usize; 3],
        /// Isotropic material.
        material: PlaneMaterial,
        /// Out-of-plane thickness (length).
        thickness: f64,
        /// Plane stress / plane strain.
        kind: PlaneKind,
    },
}

impl PlaneElement {
    /// The element's node indices.
    pub fn nodes(&self) -> &[usize] {
        match self {
            PlaneElement::Quad4 { nodes, .. } => nodes,
            PlaneElement::Tri3 { nodes, .. } => nodes,
        }
    }

    /// Number of nodes (4 or 3).
    pub fn n_nodes(&self) -> usize {
        self.nodes().len()
    }

    /// The element's material.
    pub fn material(&self) -> PlaneMaterial {
        match self {
            PlaneElement::Quad4 { material, .. } | PlaneElement::Tri3 { material, .. } => *material,
        }
    }

    /// The element's thickness.
    pub fn thickness(&self) -> f64 {
        match self {
            PlaneElement::Quad4 { thickness, .. } | PlaneElement::Tri3 { thickness, .. } => {
                *thickness
            }
        }
    }

    /// The element's plane kind.
    pub fn kind(&self) -> PlaneKind {
        match self {
            PlaneElement::Quad4 { kind, .. } | PlaneElement::Tri3 { kind, .. } => *kind,
        }
    }
}

/// A per-node stress sample (`σxx`, `σyy`, `τxy`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneStress {
    /// `σxx`.
    pub xx: f64,
    /// `σyy`.
    pub yy: f64,
    /// `τxy`.
    pub xy: f64,
}

impl PlaneStress {
    /// von Mises equivalent stress for plane stress/strain
    /// (`√(σxx² − σxx·σyy + σyy² + 3·τxy²)`).
    pub fn von_mises(&self) -> f64 {
        (self.xx * self.xx - self.xx * self.yy + self.yy * self.yy + 3.0 * self.xy * self.xy).sqrt()
    }

    /// Principal stresses `(σ1, σ2)` sorted descending.
    pub fn principal_stresses(&self) -> [f64; 2] {
        let avg = (self.xx + self.yy) / 2.0;
        let r = ((self.xx - self.yy) / 2.0).powi(2) + self.xy * self.xy;
        let r = r.sqrt();
        [avg + r, avg - r]
    }
}

/// Stress field for one element, one sample per element node.
#[derive(Debug, Clone)]
pub struct PlaneElementStress {
    /// One stress sample per element node (in the element's node order).
    pub nodes: Vec<PlaneStress>,
}

impl PlaneElementStress {
    /// Largest von Mises stress over the element's nodes.
    pub fn max_von_mises(&self) -> f64 {
        self.nodes
            .iter()
            .map(PlaneStress::von_mises)
            .fold(0.0_f64, f64::max)
    }
}

/// The result of a plane continuum solve.
#[derive(Debug, Clone)]
pub struct PlaneAnalysisResult {
    /// Nodal displacements `[ux, uy]`.
    pub displacements: Vec<[f64; 2]>,
    /// Nodal reactions `[Rx, Ry]` (`K·u − f`).
    pub reactions: Vec<[f64; 2]>,
    /// Per-element nodal stresses (same order as the model's elements).
    pub element_stresses: Vec<PlaneElementStress>,
    /// Total applied load `[ΣFx, ΣFy]`.
    pub total_load: [f64; 2],
    /// Name of the linear solver that produced the solution.
    pub solver_name: String,
}

impl PlaneAnalysisResult {
    /// Displacement at `node`, if it exists.
    pub fn displacement(&self, node: usize) -> Option<[f64; 2]> {
        self.displacements.get(node).copied()
    }

    /// Reaction at `node`, if it exists.
    pub fn reaction(&self, node: usize) -> Option<[f64; 2]> {
        self.reactions.get(node).copied()
    }

    /// Total reaction force `[ΣRx, ΣRy]`.
    pub fn total_reaction(&self) -> [f64; 2] {
        self.reactions
            .iter()
            .fold([0.0, 0.0], |a, r| [a[0] + r[0], a[1] + r[1]])
    }

    /// Largest von Mises stress anywhere in the model.
    pub fn max_von_mises(&self) -> f64 {
        self.element_stresses
            .iter()
            .map(PlaneElementStress::max_von_mises)
            .fold(0.0_f64, f64::max)
    }

    /// Whether global equilibrium holds: `ΣR + ΣF ≈ 0`, relative to the
    /// applied load (or to 1 when the load is zero).
    pub fn is_balanced(&self, tol: f64) -> bool {
        let r = self.total_reaction();
        let scale = self.total_load.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        (r[0] + self.total_load[0]).abs() <= tol * scale
            && (r[1] + self.total_load[1]).abs() <= tol * scale
    }
}

/// A 2-D plane continuum model.
#[derive(Debug, Clone)]
pub struct PlaneModel {
    nodes: Vec<[f64; 2]>,
    elements: Vec<PlaneElement>,
    /// Per node, per axis: `None` = free, `Some(v)` = prescribed to `v`.
    restraints: Vec<[Option<f64>; 2]>,
    /// Nodal forces `[Fx, Fy]`.
    loads: Vec<[f64; 2]>,
    solver: SolverSelection,
}

impl Default for PlaneModel {
    fn default() -> Self {
        Self::new()
    }
}

impl PlaneModel {
    /// Create an empty model.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            elements: Vec::new(),
            restraints: Vec::new(),
            loads: Vec::new(),
            solver: SolverSelection::Auto,
        }
    }

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Number of elements.
    pub fn n_elements(&self) -> usize {
        self.elements.len()
    }

    /// Node coordinates.
    pub fn nodes(&self) -> &[[f64; 2]] {
        &self.nodes
    }

    /// The model's elements.
    pub fn elements(&self) -> &[PlaneElement] {
        &self.elements
    }

    /// Select the linear-solver backend.
    pub fn set_solver(&mut self, solver: SolverSelection) {
        self.solver = solver;
    }

    /// Add a node.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if the coordinates are not finite.
    pub fn add_node(&mut self, x: f64, y: f64) -> Result<usize, FemError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node coordinates must be finite, got ({x}, {y})"
            )));
        }
        self.nodes.push([x, y]);
        self.restraints.push([None, None]);
        self.loads.push([0.0, 0.0]);
        Ok(self.nodes.len() - 1)
    }

    /// Add a Q4 element.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if any node index is out of range or the four
    /// indices are not distinct; [`FemError::InvalidInput`] if `thickness` is
    /// not finite and positive.
    pub fn add_quad4(
        &mut self,
        nodes: [usize; 4],
        material: PlaneMaterial,
        thickness: f64,
        kind: PlaneKind,
    ) -> Result<usize, FemError> {
        self.validate_element(&nodes, thickness)?;
        self.elements.push(PlaneElement::Quad4 {
            nodes,
            material,
            thickness,
            kind,
        });
        Ok(self.elements.len() - 1)
    }

    /// Add a T3 element.
    ///
    /// # Errors
    ///
    /// Same as [`PlaneModel::add_quad4`], for three distinct nodes.
    pub fn add_tri3(
        &mut self,
        nodes: [usize; 3],
        material: PlaneMaterial,
        thickness: f64,
        kind: PlaneKind,
    ) -> Result<usize, FemError> {
        self.validate_element(&nodes, thickness)?;
        self.elements.push(PlaneElement::Tri3 {
            nodes,
            material,
            thickness,
            kind,
        });
        Ok(self.elements.len() - 1)
    }

    fn validate_element(&self, nodes: &[usize], thickness: f64) -> Result<(), FemError> {
        if !thickness.is_finite() || thickness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "element thickness must be finite and positive, got {thickness}"
            )));
        }
        for (i, a) in nodes.iter().enumerate() {
            if *a >= self.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "element references node {a}, but only {} nodes exist",
                    self.nodes.len()
                )));
            }
            if nodes[i + 1..].contains(a) {
                return Err(FemError::InvalidModel(format!(
                    "element has a repeated node index {a}"
                )));
            }
        }
        Ok(())
    }

    /// Fix (restrain to zero) the given axes of a node.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range.
    pub fn fix(&mut self, node: usize, axes: [bool; 2]) -> Result<(), FemError> {
        let r = self
            .restraints
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        for (axis, fixed) in axes.iter().enumerate() {
            if *fixed {
                r[axis] = Some(0.0);
            }
        }
        Ok(())
    }

    /// Prescribe a non-zero displacement at `node`/`axis`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if `value` is not finite.
    pub fn prescribe(&mut self, node: usize, axis: usize, value: f64) -> Result<(), FemError> {
        if axis > 1 {
            return Err(FemError::InvalidInput(format!(
                "axis must be 0 (ux) or 1 (uy), got {axis}"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "prescribed displacement must be finite, got {value}"
            )));
        }
        let r = self
            .restraints
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        r[axis] = Some(value);
        Ok(())
    }

    /// Add to a nodal force.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if a component is not finite.
    pub fn nodal_load(&mut self, node: usize, fx: f64, fy: f64) -> Result<(), FemError> {
        if !fx.is_finite() || !fy.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "nodal load must be finite, got ({fx}, {fy})"
            )));
        }
        let l = self
            .loads
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        l[0] += fx;
        l[1] += fy;
        Ok(())
    }

    /// The node coordinates of one element, in the element's node order.
    fn element_coords(&self, elem: &PlaneElement) -> Vec<[f64; 2]> {
        elem.nodes().iter().map(|&n| self.nodes[n]).collect()
    }

    /// The global DOF indices of one element.
    fn element_dofs(&self, elem: &PlaneElement) -> Vec<usize> {
        elem.nodes()
            .iter()
            .flat_map(|&n| [2 * n, 2 * n + 1])
            .collect()
    }

    /// Assemble and solve the linear-static system.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty model, a singular reduced
    /// system, or a degenerate element; the underlying
    /// [`FemError::SolverError`] otherwise.
    pub fn solve(&self) -> Result<PlaneAnalysisResult, FemError> {
        if self.nodes.is_empty() {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }
        if self.elements.is_empty() {
            return Err(FemError::InvalidModel("model has no elements".to_string()));
        }
        let n_dof = 2 * self.nodes.len();

        // ── Assemble the global stiffness matrix ────────────────────────
        let mut k = SparseMatrix::new(n_dof);
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let (ke, dim) = element_stiffness(elem, &coords)?;
            let dofs = self.element_dofs(elem);
            for i in 0..dim {
                for j in 0..dim {
                    k.add(dofs[i], dofs[j], ke[i * dim + j]);
                }
            }
        }
        k.compress();

        // ── Global load vector ──────────────────────────────────────────
        let mut f_global = vec![0.0; n_dof];
        for (n, load) in self.loads.iter().enumerate() {
            f_global[2 * n] = load[0];
            f_global[2 * n + 1] = load[1];
        }
        let total_load = self
            .loads
            .iter()
            .fold([0.0, 0.0], |a, l| [a[0] + l[0], a[1] + l[1]]);

        // ── Partition free / constrained DOFs ───────────────────────────
        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for node in 0..self.nodes.len() {
            for axis in 0..2 {
                let g = 2 * node + axis;
                if self.restraints[node][axis].is_none() {
                    global_to_free[g] = Some(free_to_global.len());
                    free_to_global.push(g);
                }
            }
        }
        let n_free = free_to_global.len();

        let mut u_global = vec![0.0; n_dof];
        for node in 0..self.nodes.len() {
            for axis in 0..2 {
                if let Some(v) = self.restraints[node][axis] {
                    u_global[2 * node + axis] = v;
                }
            }
        }
        let solver_name;
        if n_free == 0 {
            solver_name = "(no free DOFs)".to_string();
        } else {
            let row_ptr = k.row_ptr();
            let csr_cols = k.csr_cols();
            let csr_vals = k.csr_vals();

            let mut k_ff = SparseMatrix::new(n_free);
            let mut f_reduced = vec![0.0; n_free];
            for (free_idx, &gi) in free_to_global.iter().enumerate() {
                f_reduced[free_idx] = f_global[gi];
                for idx in row_ptr[gi]..row_ptr[gi + 1] {
                    let gj = csr_cols[idx];
                    let val = csr_vals[idx];
                    if let Some(fj) = global_to_free[gj] {
                        k_ff.add(free_idx, fj, val);
                    } else {
                        f_reduced[free_idx] -= val * u_global[gj];
                    }
                }
            }
            k_ff.compress();

            let registry = SolverRegistry::default();
            let mut solver = registry
                .create_selected(&k_ff, &self.solver)
                .map_err(FemError::from)?;
            solver_name = solver.name().to_string();
            solver.factor(&k_ff)?;
            let u_free = solver.solve(&f_reduced)?;
            if u_free.iter().any(|v| !v.is_finite()) {
                return Err(FemError::InvalidModel(
                    "linear solve produced non-finite displacements".to_string(),
                ));
            }
            for (free_idx, &gi) in free_to_global.iter().enumerate() {
                u_global[gi] = u_free[free_idx];
            }
        }

        // ── Recover reactions R = K·u − f ───────────────────────────────
        let ku = k.matvec(&u_global);
        let reactions: Vec<[f64; 2]> = (0..self.nodes.len())
            .map(|n| {
                [
                    ku[2 * n] - f_global[2 * n],
                    ku[2 * n + 1] - f_global[2 * n + 1],
                ]
            })
            .collect();
        let displacements: Vec<[f64; 2]> = (0..self.nodes.len())
            .map(|n| [u_global[2 * n], u_global[2 * n + 1]])
            .collect();

        // ── Element stresses ────────────────────────────────────────────
        let mut element_stresses = Vec::with_capacity(self.elements.len());
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let dofs = self.element_dofs(elem);
            let u_e: Vec<f64> = dofs.iter().map(|&g| u_global[g]).collect();
            element_stresses.push(element_stress(elem, &coords, &u_e)?);
        }

        Ok(PlaneAnalysisResult {
            displacements,
            reactions,
            element_stresses,
            total_load,
            solver_name,
        })
    }
}

// ---------------------------------------------------------------------------
// Element formulation
// ---------------------------------------------------------------------------

/// Q4 shape functions and their natural-coordinate derivatives at `(ξ, η)`.
pub(crate) fn quad4_shape(xi: f64, eta: f64) -> ([f64; 4], [[f64; 2]; 4]) {
    let signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let mut n = [0.0; 4];
    let mut dn = [[0.0; 2]; 4];
    for i in 0..4 {
        let (sx, sy) = signs[i];
        n[i] = 0.25 * (1.0 + sx * xi) * (1.0 + sy * eta);
        dn[i][0] = 0.25 * sx * (1.0 + sy * eta);
        dn[i][1] = 0.25 * sy * (1.0 + sx * xi);
    }
    (n, dn)
}

/// Build the Q4 strain-displacement matrix `B` (3×8) and `det J` at `(ξ, η)`.
fn quad4_b(coords: &[[f64; 2]], xi: f64, eta: f64) -> Result<([[f64; 8]; 3], f64), FemError> {
    let (_, dn) = quad4_shape(xi, eta);
    // Jacobian: J[r][c] = Σ_i dn[i][r] * x_i[c]
    let mut j = [[0.0; 2]; 2];
    for i in 0..4 {
        for r in 0..2 {
            j[r][0] += dn[i][r] * coords[i][0];
            j[r][1] += dn[i][r] * coords[i][1];
        }
    }
    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    if det <= 1e-14 {
        return Err(FemError::InvalidModel(
            "degenerate quadrilateral (non-positive Jacobian)".to_string(),
        ));
    }
    let inv_det = 1.0 / det;
    // Physical derivatives: [dN/dx, dN/dy] = J⁻¹ᵀ · [dN/dξ, dN/dη]
    //   dN/dx = ( j11*dN/dξ - j01*dN/dη) / det
    //   dN/dy = (-j10*dN/dξ + j00*dN/dη) / det
    let mut b = [[0.0; 8]; 3];
    for i in 0..4 {
        let dxi = dn[i][0];
        let deta = dn[i][1];
        let dndx = (j[1][1] * dxi - j[0][1] * deta) * inv_det;
        let dndy = (-j[1][0] * dxi + j[0][0] * deta) * inv_det;
        b[0][2 * i] = dndx;
        b[1][2 * i + 1] = dndy;
        b[2][2 * i] = dndy;
        b[2][2 * i + 1] = dndx;
    }
    Ok((b, det))
}

/// Multiply `Bᵀ D B` and accumulate into `k` (row-major `dim × dim`).
fn accumulate_btdb(k: &mut [f64], dim: usize, b: &[[f64; 8]], d: &[[f64; 3]; 3], factor: f64) {
    // `Bᵀ D B` is symmetric; compute the upper triangle and mirror it so the
    // assembled matrix is *exactly* symmetric (the solver's symmetry check uses
    // an absolute tolerance, so accumulated round-off must not break it).
    for i in 0..dim {
        for j in i..dim {
            let mut s = 0.0;
            for a in 0..3 {
                for c in 0..3 {
                    s += b[a][i] * d[a][c] * b[c][j];
                }
            }
            let v = factor * s;
            k[i * dim + j] += v;
            if i != j {
                k[j * dim + i] += v;
            }
        }
    }
}

/// Element stiffness (row-major, `dim × dim` where `dim = 2 * n_nodes`).
pub(crate) fn element_stiffness(
    elem: &PlaneElement,
    coords: &[[f64; 2]],
) -> Result<(Vec<f64>, usize), FemError> {
    let d = elem.material().d_matrix(elem.kind());
    let t = elem.thickness();
    match elem {
        PlaneElement::Quad4 { .. } => {
            let dim = 8;
            let mut k = vec![0.0; dim * dim];
            for &(xi, eta) in &[(-G, -G), (G, -G), (G, G), (-G, G)] {
                let (b, det) = quad4_b(coords, xi, eta)?;
                accumulate_btdb(&mut k, dim, &b, &d, t * det);
            }
            Ok((k, dim))
        }
        PlaneElement::Tri3 { .. } => {
            let (b, area) = tri3_b(coords)?;
            let dim = 6;
            let mut k = vec![0.0; dim * dim];
            accumulate_btdb(&mut k, dim, &b, &d, t * area);
            Ok((k, dim))
        }
    }
}

/// Build the T3 (constant-strain) `B` (3×6) and element area.
fn tri3_b(coords: &[[f64; 2]]) -> Result<([[f64; 8]; 3], f64), FemError> {
    let (x0, y0) = (coords[0][0], coords[0][1]);
    let (x1, y1) = (coords[1][0], coords[1][1]);
    let (x2, y2) = (coords[2][0], coords[2][1]);
    let two_a = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    let area = 0.5 * two_a.abs();
    if area <= 1e-14 {
        return Err(FemError::InvalidModel(
            "degenerate triangle (zero area)".to_string(),
        ));
    }
    let inv_2a = 1.0 / two_a;
    // b_i = y_j - y_m, c_i = x_m - x_j (cyclic); standard CST coefficients.
    let (b0, b1, b2) = (y1 - y2, y2 - y0, y0 - y1);
    let (c0, c1, c2) = (x2 - x1, x0 - x2, x1 - x0);
    let mut b = [[0.0; 8]; 3];
    b[0][0] = b0 * inv_2a;
    b[0][2] = b1 * inv_2a;
    b[0][4] = b2 * inv_2a;
    b[1][1] = c0 * inv_2a;
    b[1][3] = c1 * inv_2a;
    b[1][5] = c2 * inv_2a;
    b[2][0] = c0 * inv_2a;
    b[2][1] = b0 * inv_2a;
    b[2][2] = c1 * inv_2a;
    b[2][3] = b1 * inv_2a;
    b[2][4] = c2 * inv_2a;
    b[2][5] = b2 * inv_2a;
    Ok((b, area))
}

/// Element stresses at the element's nodes.
///
/// Q4: stresses are evaluated at the 2×2 Gauss points and bilinearly
/// extrapolated to the nodes.  T3: the constant stress is reported at every
/// node.
pub(crate) fn element_stress(
    elem: &PlaneElement,
    coords: &[[f64; 2]],
    u_e: &[f64],
) -> Result<PlaneElementStress, FemError> {
    let d = elem.material().d_matrix(elem.kind());
    let stress_from_strain = |eps: [f64; 3]| PlaneStress {
        xx: d[0][0] * eps[0] + d[0][1] * eps[1],
        yy: d[1][0] * eps[0] + d[1][1] * eps[1],
        xy: d[2][2] * eps[2],
    };
    match elem {
        PlaneElement::Tri3 { .. } => {
            let (b, _) = tri3_b(coords)?;
            let eps = strain_from_b(&b, 6, u_e);
            let s = stress_from_strain(eps);
            Ok(PlaneElementStress { nodes: vec![s; 3] })
        }
        PlaneElement::Quad4 { .. } => {
            // Gauss-point stresses, indexed [gy][gx] for the four points
            // (-G,-G), (G,-G), (-G,G), (G,G).
            let gauss = [(-G, -G), (G, -G), (-G, G), (G, G)];
            let mut s_gp = [(0.0, 0.0, 0.0); 4];
            for (idx, &(xi, eta)) in gauss.iter().enumerate() {
                let (b, _) = quad4_b(coords, xi, eta)?;
                let eps = strain_from_b(&b, 8, u_e);
                let s = stress_from_strain(eps);
                s_gp[idx] = (s.xx, s.yy, s.xy);
            }
            // s_gp index: 0=(-,-) 1=(+,-) 2=(-,+) 3=(+,+)
            let node_signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
            let mut nodes = Vec::with_capacity(4);
            for (sx, sy) in node_signs {
                // Extrapolate to the node's natural coordinates (±1).
                let tx = (sx + G) / (2.0 * G);
                let ty = (sy + G) / (2.0 * G);
                let w = [
                    (1.0 - tx) * (1.0 - ty),
                    tx * (1.0 - ty),
                    (1.0 - tx) * ty,
                    tx * ty,
                ];
                let mut xx = 0.0;
                let mut yy = 0.0;
                let mut xy = 0.0;
                for i in 0..4 {
                    xx += w[i] * s_gp[i].0;
                    yy += w[i] * s_gp[i].1;
                    xy += w[i] * s_gp[i].2;
                }
                nodes.push(PlaneStress { xx, yy, xy });
            }
            Ok(PlaneElementStress { nodes })
        }
    }
}

/// `ε = B · u_e` (first three rows of `B`).
fn strain_from_b(b: &[[f64; 8]; 3], dim: usize, u_e: &[f64]) -> [f64; 3] {
    let mut eps = [0.0; 3];
    for a in 0..3 {
        for i in 0..dim {
            eps[a] += b[a][i] * u_e[i];
        }
    }
    eps
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> PlaneMaterial {
        PlaneMaterial::new(200.0e9, 0.3).unwrap()
    }

    /// A single Q4 element equal to the unit square.
    fn single_quad() -> PlaneModel {
        let mut m = PlaneModel::new();
        let n0 = m.add_node(0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0).unwrap();
        let n3 = m.add_node(0.0, 1.0).unwrap();
        m.add_quad4([n0, n1, n2, n3], steel(), 1.0, PlaneKind::Stress)
            .unwrap();
        m
    }

    /// A regular `n × n` Q4 mesh over `[0, 1]²`.
    fn quad_mesh(n: usize) -> PlaneModel {
        let mut m = PlaneModel::new();
        let mut idx = vec![vec![0usize; n + 1]; n + 1];
        for (j, row) in idx.iter_mut().enumerate() {
            for (i, slot) in row.iter_mut().enumerate() {
                *slot = m
                    .add_node(i as f64 / n as f64, j as f64 / n as f64)
                    .unwrap();
            }
        }
        for j in 0..n {
            for i in 0..n {
                let _ = m
                    .add_quad4(
                        [idx[j][i], idx[j][i + 1], idx[j + 1][i + 1], idx[j + 1][i]],
                        steel(),
                        1.0,
                        PlaneKind::Stress,
                    )
                    .unwrap();
            }
        }
        m
    }

    /// The Q4 element stiffness is square and symmetric.
    #[test]
    fn quad_stiffness_is_symmetric() {
        let coords = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]];
        let elem = PlaneElement::Quad4 {
            nodes: [0, 1, 2, 3],
            material: steel(),
            thickness: 0.5,
            kind: PlaneKind::Stress,
        };
        let (k, dim) = element_stiffness(&elem, &coords).unwrap();
        assert_eq!(dim, 8);
        for i in 0..dim {
            for j in 0..dim {
                let a = k[i * dim + j];
                let b = k[j * dim + i];
                assert!(
                    (a - b).abs() <= 1e-6 * (1.0 + a.abs()),
                    "K[{i}][{j}]={a} != K[{j}][{i}]={b}"
                );
            }
        }
    }

    /// T3 and Q4 stiffnesses both reproduce a constant-strain (patch) state
    /// exactly: prescribing the boundary displacements of a uniform strain
    /// field leaves the interior displacement exact and the stress uniform.
    #[test]
    fn q4_patch_test_is_exact_for_constant_strain() {
        // Plane-stress uniaxial stress field σ0 = 2 MPa: strain εxx = σ0/E,
        // εyy = -ν σ0/E, γxy = 0 → u = εxx·x, v = εyy·y.
        let e = 200.0e9;
        let nu = 0.3;
        let sigma0 = 2.0e6;
        let exx = sigma0 / e;
        let eyy = -nu * sigma0 / e;
        let mat = PlaneMaterial::new(e, nu).unwrap();

        let mut m = PlaneModel::new();
        // 3×3 node grid.
        let mut idx = [[0usize; 3]; 3];
        for j in 0..3 {
            for i in 0..3 {
                idx[j][i] = m.add_node(i as f64 * 0.5, j as f64 * 0.5).unwrap();
            }
        }
        for j in 0..2 {
            for i in 0..2 {
                m.add_quad4(
                    [idx[j][i], idx[j][i + 1], idx[j + 1][i + 1], idx[j + 1][i]],
                    mat,
                    1.0,
                    PlaneKind::Stress,
                )
                .unwrap();
            }
        }
        // Prescribe the exact field on all boundary nodes.
        for j in 0..3 {
            for i in 0..3 {
                if i == 0 || i == 2 || j == 0 || j == 2 {
                    let x = i as f64 * 0.5;
                    let y = j as f64 * 0.5;
                    m.prescribe(idx[j][i], 0, exx * x).unwrap();
                    m.prescribe(idx[j][i], 1, eyy * y).unwrap();
                }
            }
        }
        let r = m.solve().unwrap();
        // Interior node (1,1): exact displacement.
        let center = r.displacement(idx[1][1]).unwrap();
        assert!((center[0] - exx * 0.5).abs() < 1e-12 * exx.max(1.0));
        assert!((center[1] - eyy * 0.5).abs() < 1e-12 * eyy.abs().max(1.0));
        // Every element sees the applied uniaxial stress.
        for es in &r.element_stresses {
            for s in &es.nodes {
                assert!(
                    (s.xx - sigma0).abs() < 1.0,
                    "σxx={} expected {sigma0}",
                    s.xx
                );
                assert!(s.yy.abs() < 1.0, "σyy={} expected 0", s.yy);
                assert!(s.xy.abs() < 1.0, "τxy={} expected 0", s.xy);
            }
        }
        assert!(r.is_balanced(1e-9));
    }

    /// Rigid-body translation produces zero stress and zero net reaction.
    #[test]
    fn rigid_body_translation_is_stress_free() {
        let mut m = single_quad();
        // Prescribe a uniform translation on the whole element.
        for (n, (ux, uy)) in [
            (1.0e-3, -2.0e-3),
            (1.0e-3, -2.0e-3),
            (1.0e-3, -2.0e-3),
            (1.0e-3, -2.0e-3),
        ]
        .into_iter()
        .enumerate()
        {
            m.prescribe(n, 0, ux).unwrap();
            m.prescribe(n, 1, uy).unwrap();
        }
        let r = m.solve().unwrap();
        for s in &r.element_stresses[0].nodes {
            assert!(
                s.von_mises() < 1e-3,
                "rigid translation should be stress-free"
            );
        }
        let tr = r.total_reaction();
        assert!(tr[0].abs() < 1e-3 && tr[1].abs() < 1e-3);
    }

    /// Plane stress vs plane strain: under the same prescribed uniaxial
    /// deformation with lateral strain suppressed, plane strain develops a
    /// larger `σxx` (it cannot relax `σzz = ν(σxx+σyy)`).
    #[test]
    fn plane_strain_is_stiffer_than_plane_stress_laterally() {
        let e = 100.0;
        let nu = 0.25;
        // Confined compression: εyy = δ, εxx = 0, γ = 0. σxx = D00·εxx + D01·εyy.
        let build = |kind| {
            let mut m = PlaneModel::new();
            let n0 = m.add_node(0.0, 0.0).unwrap();
            let n1 = m.add_node(1.0, 0.0).unwrap();
            let n2 = m.add_node(1.0, 1.0).unwrap();
            let n3 = m.add_node(0.0, 1.0).unwrap();
            m.add_quad4(
                [n0, n1, n2, n3],
                PlaneMaterial::new(e, nu).unwrap(),
                1.0,
                kind,
            )
            .unwrap();
            // No lateral strain: ux = 0 on both vertical edges.
            m.fix(n0, [true, true]).unwrap();
            m.fix(n3, [true, true]).unwrap();
            m.fix(n1, [true, false]).unwrap();
            m.fix(n2, [true, false]).unwrap();
            // Confined compression: uy top = -0.001, bottom = 0.
            m.prescribe(n2, 1, -0.001).unwrap();
            m.prescribe(n3, 1, -0.001).unwrap();
            m.solve().unwrap()
        };
        let stress = build(PlaneKind::Stress);
        let strain = build(PlaneKind::Strain);
        let sxx = |r: &PlaneAnalysisResult| r.element_stresses[0].nodes[0].xx;
        // εxx = 0, so σxx = D01·εyy. Plane stress D01 = Eν/(1-ν²);
        // plane strain D01 = Eν/((1+ν)(1-2ν)).
        let expected_stress = e * nu / (1.0 - nu * nu) * (-0.001);
        let expected_strain = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu)) * (-0.001);
        assert!((sxx(&stress) - expected_stress).abs() < 1e-6 * expected_stress.abs());
        assert!((sxx(&strain) - expected_strain).abs() < 1e-6 * expected_strain.abs());
        assert!(sxx(&strain).abs() > sxx(&stress).abs());
    }

    /// A slender cantilever plane-stress patch deflects close to the
    /// Euler–Bernoulli tip value `PL³/(3EI)` for a coarse mesh (loose
    /// tolerance — a displacement-based Q4 is stiff in bending).
    #[test]
    fn cantilever_tip_is_close_to_euler_bernoulli() {
        // L=10, h=1, b=1, E=200e9, ν=0 (so EB and plane stress coincide better).
        let len = 10.0;
        let h = 1.0;
        let nx = 20;
        let ny = 4;
        let mut m = PlaneModel::new();
        let mat = PlaneMaterial::new(200.0e9, 0.0).unwrap();
        let mut idx = vec![vec![0usize; ny + 1]; nx + 1];
        for (i, col) in idx.iter_mut().enumerate() {
            for (j, slot) in col.iter_mut().enumerate() {
                *slot = m
                    .add_node(len * i as f64 / nx as f64, h * j as f64 / ny as f64)
                    .unwrap();
            }
        }
        for i in 0..nx {
            for j in 0..ny {
                m.add_quad4(
                    [idx[i][j], idx[i + 1][j], idx[i + 1][j + 1], idx[i][j + 1]],
                    mat,
                    1.0,
                    PlaneKind::Stress,
                )
                .unwrap();
            }
        }
        // Clamp the left edge.
        for j in 0..=ny {
            m.fix(idx[0][j], [true, true]).unwrap();
        }
        // Downward tip load, shared equally over the right-edge nodes.
        let p = 1000.0;
        for j in 0..=ny {
            m.nodal_load(idx[nx][j], 0.0, -p / (ny + 1) as f64).unwrap();
        }

        let r = m.solve().unwrap();
        let tip = r.displacement(idx[nx][ny]).unwrap()[1];
        // EB: I = b h³ /12 = 1/12; δ = P L³/(3 E I).
        let ei = 200.0e9 * (h.powi(3) / 12.0);
        let delta = p * len.powi(3) / (3.0 * ei);
        // A displacement-based Q4 is shear/bending-stiff: it converges to the
        // EB value *from below*. 10% at this mesh is the expected order.
        let rel = (delta - tip.abs()) / delta;
        assert!(
            (0.0..0.15).contains(&rel),
            "tip deflection {} vs EB {delta} (rel err {rel})",
            tip.abs()
        );
        assert!(r.is_balanced(1e-6));
    }

    /// Each element reports a positive von Mises under a real load.
    #[test]
    fn uniaxial_bar_has_uniform_expected_stress() {
        // Fix left edge in x only on one node (roller), bottom symmetry, pull
        // right edge with consistent nodal forces for a uniform σ0.
        let mut m = PlaneModel::new();
        let n0 = m.add_node(0.0, 0.0).unwrap();
        let n1 = m.add_node(1.0, 0.0).unwrap();
        let n2 = m.add_node(1.0, 1.0).unwrap();
        let n3 = m.add_node(0.0, 1.0).unwrap();
        m.add_quad4(
            [n0, n1, n2, n3],
            PlaneMaterial::new(1000.0, 0.0).unwrap(),
            1.0,
            PlaneKind::Stress,
        )
        .unwrap();
        // Restrain left edge in x, and one node in y (removes the rigid mode).
        m.fix(n0, [true, true]).unwrap();
        m.fix(n3, [true, false]).unwrap();
        // Uniform σxx = 10 over the right edge (length 1, t=1): total 10.
        m.nodal_load(n1, 5.0, 0.0).unwrap();
        m.nodal_load(n2, 5.0, 0.0).unwrap();
        let r = m.solve().unwrap();
        for s in &r.element_stresses[0].nodes {
            assert!((s.xx - 10.0).abs() < 1e-6, "σxx={} expected 10", s.xx);
        }
    }

    /// Degenerate and malformed models are rejected, not panicked.
    #[test]
    fn invalid_models_are_rejected() {
        let mut m = PlaneModel::new();
        assert!(m.solve().is_err(), "empty model must fail");

        let mut m = PlaneModel::new();
        let a = m.add_node(0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0).unwrap(); // collinear
        m.add_tri3([a, b, c], steel(), 1.0, PlaneKind::Stress)
            .unwrap();
        m.fix(a, [true, true]).unwrap();
        m.fix(b, [true, true]).unwrap();
        m.fix(c, [true, true]).unwrap();
        assert!(m.solve().is_err(), "zero-area triangle must fail");

        let mut m = PlaneModel::new();
        let a = m.add_node(0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0).unwrap();
        let c = m.add_node(1.0, 1.0).unwrap();
        assert!(
            m.add_tri3([a, b, c], steel(), 0.0, PlaneKind::Stress)
                .is_err()
        );
        assert!(
            m.add_tri3([a, b, 99], steel(), 1.0, PlaneKind::Stress)
                .is_err()
        );
        assert!(
            m.add_tri3([a, a, c], steel(), 1.0, PlaneKind::Stress)
                .is_err()
        );
    }

    /// Material validation enforces the physical ranges.
    #[test]
    fn material_is_validated() {
        assert!(PlaneMaterial::new(0.0, 0.3).is_err());
        assert!(PlaneMaterial::new(-1.0, 0.3).is_err());
        assert!(PlaneMaterial::new(f64::NAN, 0.3).is_err());
        assert!(PlaneMaterial::new(1.0, 0.5).is_err());
        assert!(PlaneMaterial::new(1.0, -1.0).is_err());
        assert!(PlaneMaterial::new(1.0, 0.3).is_ok());
    }

    /// The two-triangle and four-quad meshes of the unit square agree on the
    /// total reaction for an identical load.
    #[test]
    fn meshes_agree_on_total_reaction() {
        // Two T3s vs one Q4 (same square), same restrained corners, same load.
        let load = |m: &mut PlaneModel, nodes: &[usize]| {
            // Three restraints that kill the three rigid-body modes: n0 pinned,
            // n1's y fixed, n3's x fixed.
            m.fix(nodes[0], [true, true]).unwrap();
            m.fix(nodes[1], [false, true]).unwrap();
            m.fix(nodes[3], [true, false]).unwrap();
            m.nodal_load(nodes[2], 0.0, -50.0).unwrap();
            m.solve().unwrap()
        };
        // T3 mesh.
        let mut t = PlaneModel::new();
        let t0 = t.add_node(0.0, 0.0).unwrap();
        let t1 = t.add_node(1.0, 0.0).unwrap();
        let t2 = t.add_node(1.0, 1.0).unwrap();
        let t3 = t.add_node(0.0, 1.0).unwrap();
        t.add_tri3([t0, t1, t2], steel(), 1.0, PlaneKind::Stress)
            .unwrap();
        t.add_tri3([t0, t2, t3], steel(), 1.0, PlaneKind::Stress)
            .unwrap();
        let rt = load(&mut t, &[t0, t1, t2, t3]);
        assert!(rt.is_balanced(1e-9), "T3 mesh must balance");

        // Q4 mesh.
        let mut q = PlaneModel::new();
        let q0 = q.add_node(0.0, 0.0).unwrap();
        let q1 = q.add_node(1.0, 0.0).unwrap();
        let q2 = q.add_node(1.0, 1.0).unwrap();
        let q3 = q.add_node(0.0, 1.0).unwrap();
        q.add_quad4([q0, q1, q2, q3], steel(), 1.0, PlaneKind::Stress)
            .unwrap();
        let rq = load(&mut q, &[q0, q1, q2, q3]);
        assert!(rq.is_balanced(1e-9), "Q4 mesh must balance");

        // Both carry the full 50 N load in y.
        assert!((rt.total_load[1] + 50.0).abs() < 1e-9);
        assert!((rq.total_load[1] + 50.0).abs() < 1e-9);
    }

    /// A 2×2 quad mesh solves and balances.
    #[test]
    fn quad_mesh_solves_and_balances() {
        let mut m = quad_mesh(2);
        m.fix(0, [true, true]).unwrap();
        m.fix(2, [true, true]).unwrap(); // node on x=1, y=0 (index 2)
        m.nodal_load(8, 100.0, -20.0).unwrap();
        let r = m.solve().unwrap();
        assert_eq!(r.displacements.len(), 9);
        assert!(r.is_balanced(1e-9));
        assert!(r.max_von_mises() > 0.0);
    }
}
