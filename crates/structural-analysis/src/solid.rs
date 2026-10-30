//! Linear-static **3-D solid** analysis: the 8-node hexahedron **Hex8** and the
//! 4-node tetrahedron **Tet4**, with three translational DOF per node
//! (`ux`, `uy`, `uz`).
//!
//! This is the three-dimensional companion to [`crate::plane`]: same
//! displacement-based, small-strain, isotropic linear-elastic formulation, but
//! with the full 6-component stress/strain state.
//!
//! ## Scope
//!
//! - **Kinematics**: full 3-D continuum; `ε = {εxx, εyy, εzz, γxy, γyz, γzx}`.
//! - **Analysis**: linear static, small strain, isotropic linear-elastic.
//! - **Hex8 integration**: full 2×2×2 Gauss (eight points).
//! - **Tet4**: constant strain (one-point exact).
//! - **Loads**: nodal forces; boundary displacements may be prescribed.
//! - **Results**: nodal displacements, reactions, and per-node element stresses
//!   (normal + shear components and von Mises).  Hex8 Gauss-point stresses are
//!   trilinearly extrapolated to the nodes; Tet4 is constant.
//!
//! ## Conventions
//!
//! - Global DOF: `[ux, uy, uz]` per node; `dof(node, d) = 3*node + d`.
//! - Hex8 node order (natural coordinates): bottom face counter-clockwise
//!   (`(-1,-1,-1)`, `(1,-1,-1)`, `(1,1,-1)`, `(-1,1,-1)`), then the top face in
//!   the same order.
//! - Reactions follow the crate-wide convention `R = K·u − f` (global).

use crate::beam_fem::FemError;
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// `1/√3` — the 2-point Gauss abscissa.
const G: f64 = 0.577_350_269_189_625_7;

/// Hex8 natural-node sign pattern; index order matches the documented node
/// order and the Gauss-point traversal.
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

/// Isotropic linear-elastic material for a solid element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolidMaterial {
    e: f64,
    nu: f64,
}

impl SolidMaterial {
    /// Create a validated material.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] unless `E` is finite and strictly positive
    /// and `ν` is finite and lies in `(-1, 0.5)`.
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

    /// Lamé parameters `(λ, μ)`.
    fn lames(&self) -> (f64, f64) {
        let lambda = self.e * self.nu / ((1.0 + self.nu) * (1.0 - 2.0 * self.nu));
        let mu = self.e / (2.0 * (1.0 + self.nu));
        (lambda, mu)
    }

    /// The 6×6 isotropic elastic matrix, strain order
    /// `[εxx, εyy, εzz, γxy, γyz, γzx]`.
    fn d_matrix(&self) -> [[f64; 6]; 6] {
        let (l, m) = self.lames();
        let mut d = [[0.0; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                d[i][j] = l;
            }
            d[i][i] = l + 2.0 * m;
        }
        d[3][3] = m;
        d[4][4] = m;
        d[5][5] = m;
        d
    }
}

/// A solid continuum element.
#[derive(Debug, Clone)]
pub enum SolidElement {
    /// 8-node isoparametric hexahedron (2×2×2 Gauss).
    Hex8 {
        /// Node indices, see the module node-order convention.
        nodes: [usize; 8],
        /// Isotropic material.
        material: SolidMaterial,
    },
    /// 4-node constant-strain tetrahedron.
    Tet4 {
        /// Node indices.
        nodes: [usize; 4],
        /// Isotropic material.
        material: SolidMaterial,
    },
}

impl SolidElement {
    /// The element's node indices.
    pub fn nodes(&self) -> &[usize] {
        match self {
            SolidElement::Hex8 { nodes, .. } => nodes,
            SolidElement::Tet4 { nodes, .. } => nodes,
        }
    }

    /// Number of nodes (8 or 4).
    pub fn n_nodes(&self) -> usize {
        self.nodes().len()
    }

    /// The element's material.
    pub fn material(&self) -> SolidMaterial {
        match self {
            SolidElement::Hex8 { material, .. } | SolidElement::Tet4 { material, .. } => *material,
        }
    }
}

/// A per-node stress sample (`σxx…τzx`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolidStress {
    /// `σxx`.
    pub xx: f64,
    /// `σyy`.
    pub yy: f64,
    /// `σzz`.
    pub zz: f64,
    /// `τxy`.
    pub xy: f64,
    /// `τyz`.
    pub yz: f64,
    /// `τzx`.
    pub zx: f64,
}

impl SolidStress {
    /// von Mises equivalent stress
    /// (`√(½[(σxx−σyy)² + (σyy−σzz)² + (σzz−σxx)² + 6(τxy²+τyz²+τzx²)])`).
    pub fn von_mises(&self) -> f64 {
        let s = 0.5
            * ((self.xx - self.yy).powi(2)
                + (self.yy - self.zz).powi(2)
                + (self.zz - self.xx).powi(2)
                + 6.0 * (self.xy * self.xy + self.yz * self.yz + self.zx * self.zx));
        s.max(0.0).sqrt()
    }

    /// First stress invariant `σxx + σyy + σzz`.
    pub fn mean(&self) -> f64 {
        (self.xx + self.yy + self.zz) / 3.0
    }

    /// Principal stresses `(σ1, σ2, σ3)` sorted descending.
    ///
    /// Computed via the analytical eigenvalue solution of the 3×3 symmetric
    /// stress tensor using the trigonometric method (guaranteed three real
    /// roots for symmetric matrices).
    pub fn principal_stresses(&self) -> [f64; 3] {
        let p1 = self.xy * self.xy + self.yz * self.yz + self.zx * self.zx;
        let q = (self.xx + self.yy + self.zz) / 3.0;
        let p2 = (self.xx - q).powi(2)
            + (self.yy - q).powi(2)
            + (self.zz - q).powi(2)
            + 2.0 * p1;
        let p = (p2 / 6.0).sqrt();

        if p < 1e-30 {
            let mut eigs = [self.xx, self.yy, self.zz];
            eigs.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
            return eigs;
        }

        let b_xx = (self.xx - q) / p;
        let b_yy = (self.yy - q) / p;
        let b_zz = (self.zz - q) / p;
        let b_xy = self.xy / p;
        let b_yz = self.yz / p;
        let b_zx = self.zx / p;
        let r = (b_xx * (b_yy * b_zz - b_yz * b_yz)
            - b_xy * (b_xy * b_zz - b_yz * b_zx)
            + b_zx * (b_xy * b_yz - b_yy * b_zx))
            / 2.0;

        let r_clamped = r.clamp(-1.0, 1.0);
        let phi = r_clamped.acos() / 3.0;

        let eig1 = q + 2.0 * p * phi.cos();
        let eig3 = q + 2.0 * p * (phi + 2.0 * std::f64::consts::FRAC_PI_3).cos();
        let eig2 = 3.0 * q - eig1 - eig3;
        [eig1, eig2, eig3]
    }
}

/// Stress field for one element, one sample per element node.
#[derive(Debug, Clone)]
pub struct SolidElementStress {
    /// One stress sample per element node (element node order).
    pub nodes: Vec<SolidStress>,
}

impl SolidElementStress {
    /// Largest von Mises stress over the element's nodes.
    pub fn max_von_mises(&self) -> f64 {
        self.nodes
            .iter()
            .map(SolidStress::von_mises)
            .fold(0.0_f64, f64::max)
    }
}

/// The result of a solid solve.
#[derive(Debug, Clone)]
pub struct SolidAnalysisResult {
    /// Nodal displacements `[ux, uy, uz]`.
    pub displacements: Vec<[f64; 3]>,
    /// Nodal reactions `[Rx, Ry, Rz]` (`K·u − f`).
    pub reactions: Vec<[f64; 3]>,
    /// Per-element nodal stresses (model element order).
    pub element_stresses: Vec<SolidElementStress>,
    /// Total applied load `[ΣFx, ΣFy, ΣFz]`.
    pub total_load: [f64; 3],
    /// Name of the linear solver that produced the solution.
    pub solver_name: String,
}

impl SolidAnalysisResult {
    /// Displacement at `node`, if it exists.
    pub fn displacement(&self, node: usize) -> Option<[f64; 3]> {
        self.displacements.get(node).copied()
    }

    /// Reaction at `node`, if it exists.
    pub fn reaction(&self, node: usize) -> Option<[f64; 3]> {
        self.reactions.get(node).copied()
    }

    /// Total reaction force `[ΣRx, ΣRy, ΣRz]`.
    pub fn total_reaction(&self) -> [f64; 3] {
        self.reactions
            .iter()
            .fold([0.0; 3], |a, r| [a[0] + r[0], a[1] + r[1], a[2] + r[2]])
    }

    /// Largest von Mises stress anywhere in the model.
    pub fn max_von_mises(&self) -> f64 {
        self.element_stresses
            .iter()
            .map(SolidElementStress::max_von_mises)
            .fold(0.0_f64, f64::max)
    }

    /// Whether global equilibrium holds: `ΣR + ΣF ≈ 0`.
    pub fn is_balanced(&self, tol: f64) -> bool {
        let r = self.total_reaction();
        let scale = self.total_load.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        (0..3).all(|i| (r[i] + self.total_load[i]).abs() <= tol * scale)
    }
}

/// A 3-D solid model.
#[derive(Debug, Clone)]
pub struct SolidModel {
    nodes: Vec<[f64; 3]>,
    elements: Vec<SolidElement>,
    /// Per node, per axis: `None` = free, `Some(v)` = prescribed.
    restraints: Vec<[Option<f64>; 3]>,
    loads: Vec<[f64; 3]>,
    solver: SolverSelection,
}

impl Default for SolidModel {
    fn default() -> Self {
        Self::new()
    }
}

impl SolidModel {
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
    pub fn nodes(&self) -> &[[f64; 3]] {
        &self.nodes
    }

    /// The model's elements.
    pub fn elements(&self) -> &[SolidElement] {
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
    /// [`FemError::InvalidInput`] if any coordinate is not finite.
    pub fn add_node(&mut self, x: f64, y: f64, z: f64) -> Result<usize, FemError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node coordinates must be finite, got ({x}, {y}, {z})"
            )));
        }
        self.nodes.push([x, y, z]);
        self.restraints.push([None, None, None]);
        self.loads.push([0.0; 3]);
        Ok(self.nodes.len() - 1)
    }

    /// Add a Hex8 element.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if any node index is out of range or not
    /// distinct.
    pub fn add_hex8(
        &mut self,
        nodes: [usize; 8],
        material: SolidMaterial,
    ) -> Result<usize, FemError> {
        self.validate_element(&nodes)?;
        self.elements.push(SolidElement::Hex8 { nodes, material });
        Ok(self.elements.len() - 1)
    }

    /// Add a Tet4 element.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if any node index is out of range or not
    /// distinct.
    pub fn add_tet4(
        &mut self,
        nodes: [usize; 4],
        material: SolidMaterial,
    ) -> Result<usize, FemError> {
        self.validate_element(&nodes)?;
        self.elements.push(SolidElement::Tet4 { nodes, material });
        Ok(self.elements.len() - 1)
    }

    fn validate_element(&self, nodes: &[usize]) -> Result<(), FemError> {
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
    pub fn fix(&mut self, node: usize, axes: [bool; 3]) -> Result<(), FemError> {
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

    /// Prescribe a non-zero displacement at `node`/`axis` (0=x, 1=y, 2=z).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if `axis > 2` or `value` is not finite.
    pub fn prescribe(&mut self, node: usize, axis: usize, value: f64) -> Result<(), FemError> {
        if axis > 2 {
            return Err(FemError::InvalidInput(format!(
                "axis must be 0 (ux), 1 (uy) or 2 (uz), got {axis}"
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
    pub fn nodal_load(&mut self, node: usize, fx: f64, fy: f64, fz: f64) -> Result<(), FemError> {
        if !fx.is_finite() || !fy.is_finite() || !fz.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "nodal load must be finite, got ({fx}, {fy}, {fz})"
            )));
        }
        let l = self
            .loads
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        l[0] += fx;
        l[1] += fy;
        l[2] += fz;
        Ok(())
    }

    fn element_coords(&self, elem: &SolidElement) -> Vec<[f64; 3]> {
        elem.nodes().iter().map(|&n| self.nodes[n]).collect()
    }

    fn element_dofs(&self, elem: &SolidElement) -> Vec<usize> {
        elem.nodes()
            .iter()
            .flat_map(|&n| [3 * n, 3 * n + 1, 3 * n + 2])
            .collect()
    }

    /// Assemble and solve the linear-static system.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty, degenerate, or unsolvable
    /// model; the underlying [`FemError::SolverError`] otherwise.
    pub fn solve(&self) -> Result<SolidAnalysisResult, FemError> {
        if self.nodes.is_empty() {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }
        if self.elements.is_empty() {
            return Err(FemError::InvalidModel("model has no elements".to_string()));
        }
        let n_dof = 3 * self.nodes.len();

        let mut k = SparseMatrix::new(n_dof);
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let (ke, dim) = element_global_stiffness(elem, &coords)?;
            let dofs = self.element_dofs(elem);
            for i in 0..dim {
                for j in 0..dim {
                    k.add(dofs[i], dofs[j], ke[i * dim + j]);
                }
            }
        }
        k.compress();

        let mut f_global = vec![0.0; n_dof];
        for (n, load) in self.loads.iter().enumerate() {
            f_global[3 * n] = load[0];
            f_global[3 * n + 1] = load[1];
            f_global[3 * n + 2] = load[2];
        }
        let total_load = self
            .loads
            .iter()
            .fold([0.0; 3], |a, l| [a[0] + l[0], a[1] + l[1], a[2] + l[2]]);

        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for node in 0..self.nodes.len() {
            for axis in 0..3 {
                let g = 3 * node + axis;
                if self.restraints[node][axis].is_none() {
                    global_to_free[g] = Some(free_to_global.len());
                    free_to_global.push(g);
                }
            }
        }
        let n_free = free_to_global.len();

        let mut u_global = vec![0.0; n_dof];
        for node in 0..self.nodes.len() {
            for axis in 0..3 {
                if let Some(v) = self.restraints[node][axis] {
                    u_global[3 * node + axis] = v;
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

        let ku = k.matvec(&u_global);
        let reactions: Vec<[f64; 3]> = (0..self.nodes.len())
            .map(|n| {
                [
                    ku[3 * n] - f_global[3 * n],
                    ku[3 * n + 1] - f_global[3 * n + 1],
                    ku[3 * n + 2] - f_global[3 * n + 2],
                ]
            })
            .collect();
        let displacements: Vec<[f64; 3]> = (0..self.nodes.len())
            .map(|n| [u_global[3 * n], u_global[3 * n + 1], u_global[3 * n + 2]])
            .collect();

        let mut element_stresses = Vec::with_capacity(self.elements.len());
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let dofs = self.element_dofs(elem);
            let u_e: Vec<f64> = dofs.iter().map(|&g| u_global[g]).collect();
            element_stresses.push(element_stress_global(elem, &coords, &u_e)?);
        }

        Ok(SolidAnalysisResult {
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

/// Hex8 shape functions and natural derivatives at `(ξ, η, ζ)`.
fn hex8_shape(xi: f64, eta: f64, zeta: f64) -> ([f64; 8], [[f64; 3]; 8]) {
    let mut n = [0.0; 8];
    let mut dn = [[0.0; 3]; 8];
    for i in 0..8 {
        let [sx, sy, sz] = HEX_SIGNS[i];
        n[i] = 0.125 * (1.0 + sx * xi) * (1.0 + sy * eta) * (1.0 + sz * zeta);
        dn[i][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        dn[i][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        dn[i][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
    }
    (n, dn)
}

/// Invert a 3×3 matrix; `None` if singular (to within a small pivot check).
fn invert3(m: [[f64; 3]; 3]) -> Option<([[f64; 3]; 3], f64)> {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() <= 1e-14 {
        return None;
    }
    let inv_det = 1.0 / det;
    let mut inv = [[0.0; 3]; 3];
    inv[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
    inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    inv[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
    inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    inv[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
    inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    Some((inv, det))
}

/// Build the Hex8 `B` (6×24) and `det J` at `(ξ, η, ζ)`.
fn hex8_b(
    coords: &[[f64; 3]],
    xi: f64,
    eta: f64,
    zeta: f64,
) -> Result<([[f64; 24]; 6], f64), FemError> {
    let (_, dn) = hex8_shape(xi, eta, zeta);
    let mut j = [[0.0; 3]; 3];
    for i in 0..8 {
        for r in 0..3 {
            for c in 0..3 {
                j[r][c] += dn[i][r] * coords[i][c];
            }
        }
    }
    let (inv, det) = invert3(j).ok_or_else(|| {
        FemError::InvalidModel("degenerate hexahedron (singular Jacobian)".to_string())
    })?;
    if det <= 0.0 {
        return Err(FemError::InvalidModel(
            "degenerate hexahedron (non-positive Jacobian)".to_string(),
        ));
    }
    let mut b = [[0.0; 24]; 6];
    for i in 0..8 {
        // dN/dx = invᵀ · dN/dξ  →  row r of invᵀ is column r of inv.
        let dxi = dn[i][0];
        let deta = dn[i][1];
        let dzeta = dn[i][2];
        let dndx = inv[0][0] * dxi + inv[1][0] * deta + inv[2][0] * dzeta;
        let dndy = inv[0][1] * dxi + inv[1][1] * deta + inv[2][1] * dzeta;
        let dndz = inv[0][2] * dxi + inv[1][2] * deta + inv[2][2] * dzeta;
        let (c0, c1, c2) = (3 * i, 3 * i + 1, 3 * i + 2);
        b[0][c0] = dndx;
        b[1][c1] = dndy;
        b[2][c2] = dndz;
        b[3][c0] = dndy;
        b[3][c1] = dndx;
        b[4][c1] = dndz;
        b[4][c2] = dndy;
        b[5][c0] = dndz;
        b[5][c2] = dndx;
    }
    Ok((b, det))
}

/// Build the Tet4 (constant-strain) `B` (6×12) and element volume.
fn tet4_b(coords: &[[f64; 3]]) -> Result<([[f64; 24]; 6], f64), FemError> {
    // J maps barycentric gradients of nodes 1..3 to physical gradients:
    // [N1,N2,N3]ᵀ = J⁻¹ (x − x0), J columns = (x1−x0, x2−x0, x3−x0).
    let d1 = [
        coords[1][0] - coords[0][0],
        coords[1][1] - coords[0][1],
        coords[1][2] - coords[0][2],
    ];
    let d2 = [
        coords[2][0] - coords[0][0],
        coords[2][1] - coords[0][1],
        coords[2][2] - coords[0][2],
    ];
    let d3 = [
        coords[3][0] - coords[0][0],
        coords[3][1] - coords[0][1],
        coords[3][2] - coords[0][2],
    ];
    // J[r][c]: row r is a coordinate direction? We need (x−x0) = J·[N1,N2,N3].
    // With columns d1,d2,d3, J = [[d1.x,d2.x,d3.x],[d1.y,d2.y,d3.y],[d1.z,d2.z,d3.z]].
    let j = [
        [d1[0], d2[0], d3[0]],
        [d1[1], d2[1], d3[1]],
        [d1[2], d2[2], d3[2]],
    ];
    let (inv, det) = invert3(j).ok_or_else(|| {
        FemError::InvalidModel("degenerate tetrahedron (zero volume)".to_string())
    })?;
    let volume = det.abs() / 6.0;
    if volume <= 1e-14 {
        return Err(FemError::InvalidModel(
            "degenerate tetrahedron (zero volume)".to_string(),
        ));
    }
    // Gradients of N1,N2,N3 are rows of inv (since [∇N1;∇N2;∇N3] = invᵀ ... ).
    // Because [N1,N2,N3] = inv·(x−x0), ∂N_k/∂x_c = inv[k][c].
    let mut g = [[0.0; 3]; 4];
    for k in 0..3 {
        for c in 0..3 {
            g[k + 1][c] = inv[k][c];
        }
    }
    for c in 0..3 {
        g[0][c] = -(g[1][c] + g[2][c] + g[3][c]);
    }
    let mut b = [[0.0; 24]; 6];
    for i in 0..4 {
        let (dndx, dndy, dndz) = (g[i][0], g[i][1], g[i][2]);
        let (c0, c1, c2) = (3 * i, 3 * i + 1, 3 * i + 2);
        b[0][c0] = dndx;
        b[1][c1] = dndy;
        b[2][c2] = dndz;
        b[3][c0] = dndy;
        b[3][c1] = dndx;
        b[4][c1] = dndz;
        b[4][c2] = dndy;
        b[5][c0] = dndz;
        b[5][c2] = dndx;
    }
    Ok((b, volume))
}

/// Accumulate `factor · Bᵀ D B` into `k` (row-major `dim × dim`), mirroring the
/// upper triangle so the matrix is exactly symmetric.
fn accumulate_btdb(k: &mut [f64], dim: usize, b: &[[f64; 24]], d: &[[f64; 6]; 6], factor: f64) {
    for i in 0..dim {
        for j in i..dim {
            let mut s = 0.0;
            for a in 0..6 {
                for c in 0..6 {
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

/// Element stiffness in the **global** frame, row-major `dim × dim` with
/// `dim = 3 · n_nodes` (24 for `Hex8`, 12 for `Tet4`).
///
/// `coords` are the node coordinates in element order; DOF indexing is
/// `3 * local_node + d` with `d` in `[ux, uy, uz]` and `local_node` the
/// **element-order** node.  That is the same global DOF order
/// [`SolidModel`](self::SolidModel) uses (`3·node + d`), and it scatters into
/// a [`FrameModel3D`](crate::FrameModel3D) through its
/// [`DofMap`](crate::DofMap) with no reordering.
///
/// The solid formulation is written directly in global coordinates — there is
/// no local element frame to rotate through — so the returned matrix *is* the
/// global stiffness.  It is assembled as
/// `K = ∫ Bᵀ·D·B dV`: full 2×2×2 Gauss (eight points) for `Hex8`, one
/// exact point for the constant-strain `Tet4`, with `D` the isotropic 6×6
/// elastic matrix in strain order `[εxx, εyy, εzz, γxy, γyz, γzx]`.
///
/// # Errors
///
/// [`FemError::InvalidModel`] for degenerate geometry (a singular or
/// non-positive Jacobian for `Hex8`, zero volume for `Tet4`).
pub fn element_global_stiffness(
    elem: &SolidElement,
    coords: &[[f64; 3]],
) -> Result<(Vec<f64>, usize), FemError> {
    let d = elem.material().d_matrix();
    match elem {
        SolidElement::Hex8 { .. } => {
            let dim = 24;
            let mut k = vec![0.0; dim * dim];
            for &[sx, sy, sz] in &HEX_SIGNS {
                let (b, det) = hex8_b(coords, G * sx, G * sy, G * sz)?;
                accumulate_btdb(&mut k, dim, &b, &d, det);
            }
            Ok((k, dim))
        }
        SolidElement::Tet4 { .. } => {
            let (b, vol) = tet4_b(coords)?;
            let dim = 12;
            let mut k = vec![0.0; dim * dim];
            accumulate_btdb(&mut k, dim, &b, &d, vol);
            Ok((k, dim))
        }
    }
}

/// `σ = D · ε`.
fn stress_from_strain(d: &[[f64; 6]; 6], eps: &[f64; 6]) -> SolidStress {
    let mut s = [0.0; 6];
    for a in 0..6 {
        for c in 0..6 {
            s[a] += d[a][c] * eps[c];
        }
    }
    SolidStress {
        xx: s[0],
        yy: s[1],
        zz: s[2],
        xy: s[3],
        yz: s[4],
        zx: s[5],
    }
}

fn strain_from_b(b: &[[f64; 24]; 6], dim: usize, u_e: &[f64]) -> [f64; 6] {
    let mut eps = [0.0; 6];
    for a in 0..6 {
        for i in 0..dim {
            eps[a] += b[a][i] * u_e[i];
        }
    }
    eps
}

/// Signed volume of a `Tet4` (positive for a right-handed node order).
///
/// This is the volume check [`FrameModel3D::add_solid_tet4`](crate::FrameModel3D::add_solid_tet4)
/// applies: a solid element added to a frame model must have a **positive**
/// volume, so an inverted node order is rejected rather than silently
/// producing a negative-Jacobian element.  ([`SolidModel`] accepts either
/// orientation — it only rejects a zero volume.)
///
/// # Errors
///
/// [`FemError::InvalidModel`] if the four nodes are coplanar (zero volume).
pub(crate) fn tet4_signed_volume(coords: &[[f64; 3]]) -> Result<f64, FemError> {
    let j = [
        [
            coords[1][0] - coords[0][0],
            coords[2][0] - coords[0][0],
            coords[3][0] - coords[0][0],
        ],
        [
            coords[1][1] - coords[0][1],
            coords[2][1] - coords[0][1],
            coords[3][1] - coords[0][1],
        ],
        [
            coords[1][2] - coords[0][2],
            coords[2][2] - coords[0][2],
            coords[3][2] - coords[0][2],
        ],
    ];
    let (_, det) = invert3(j).ok_or_else(|| {
        FemError::InvalidModel("degenerate tetrahedron (zero volume)".to_string())
    })?;
    Ok(det / 6.0)
}

/// Validate a solid element's geometry without forming its stiffness.
///
/// This is the check [`FrameModel3D`](crate::FrameModel3D) applies at
/// `add_solid_*` time (and again at the solver boundary):
///
/// - `Tet4`: the signed volume must be **positive** (right-handed node order,
///   non-degenerate);
/// - `Hex8`: the Jacobian must be non-singular and positive at **all eight**
///   2×2×2 Gauss points, i.e. the element is not inverted or tangled.
///
/// `coords` must be given in **element** node order (as
/// [`FrameModel3D::solid_coords`](crate::FrameModel3D) and
/// [`SolidModel::element_coords`] produce).
///
/// # Errors
///
/// [`FemError::InvalidModel`] describing the degeneracy.
pub(crate) fn validate_element_geometry(
    elem: &SolidElement,
    coords: &[[f64; 3]],
) -> Result<(), FemError> {
    match elem {
        SolidElement::Tet4 { .. } => {
            let vol = tet4_signed_volume(coords)?;
            if vol <= 1e-14 {
                return Err(FemError::InvalidModel(format!(
                    "solid Tet4 has non-positive volume {vol:.6e}: the node order is \
                     inverted or the element is degenerate"
                )));
            }
            Ok(())
        }
        SolidElement::Hex8 { .. } => {
            for &[sx, sy, sz] in &HEX_SIGNS {
                hex8_b(coords, G * sx, G * sy, G * sz)?;
            }
            Ok(())
        }
    }
}

/// Consistent nodal loads for a **uniform body load** on a solid element, in
/// the **global** frame: `dim = 3 · n_nodes` components in
/// `3 * local_node + d` order with `d` in `[ux, uy, uz]` — the same order
/// [`element_global_stiffness`] uses.
///
/// # Formula
///
/// ```text
/// f_e[3·i + k] = magnitude · direction[k] · ∫_V N_i(ξ, η, ζ) dV
/// ```
///
/// with `N_i` the element shape functions, `direction` the load axis and
/// `magnitude` the force per unit **volume** (N/m³).  The integral is evaluated
/// with the Gauss order of the element family:
///
/// - `Hex8`: **2×2×2** (eight points, unit weights), `∫ N_i dV = Σ_gp N_i(gp)·detJ(gp)`;
/// - `Tet4`: **one point** (exact for the linear shape functions),
///   `∫ N_i dV = V/4` for every node.
///
/// Because the shape functions form a partition of unity, `Σ_i f_e[3·i + k]`
/// is exactly `magnitude · V · direction[k]`, and the moment of the consistent
/// loads about the origin is exactly `(magnitude · V · direction) × r_centroid`
/// — the load vector is statically equivalent to the resultant acting at the
/// element's centroid.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if `magnitude` or any component of `direction`
/// is non-finite, or a resulting load component is non-finite;
/// [`FemError::InvalidModel`] for degenerate geometry.
pub fn element_body_load(
    elem: &SolidElement,
    coords: &[[f64; 3]],
    direction: [f64; 3],
    magnitude: f64,
) -> Result<Vec<f64>, FemError> {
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
    let n_nodes = elem.n_nodes();
    // ∫ N_i dV per node.
    let integrals: Vec<f64> = match elem {
        SolidElement::Hex8 { .. } => {
            // 2×2×2 Gauss, unit weights: ∫ N_i dV = Σ_gp N_i(gp) · detJ(gp).
            let mut acc = vec![0.0; 8];
            for &[sx, sy, sz] in &HEX_SIGNS {
                let (_, det) = hex8_b(coords, G * sx, G * sy, G * sz)?;
                let (n, _) = hex8_shape(G * sx, G * sy, G * sz);
                for i in 0..8 {
                    acc[i] += n[i] * det;
                }
            }
            acc
        }
        SolidElement::Tet4 { .. } => {
            let (_, vol) = tet4_b(coords)?;
            vec![vol / 4.0; 4]
        }
    };
    let mut f = vec![0.0; 3 * n_nodes];
    for i in 0..n_nodes {
        for k in 0..3 {
            let v = magnitude * direction[k] * integrals[i];
            if !v.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "solid load produced a non-finite component at node {i}, axis {k}: {v}"
                )));
            }
            f[3 * i + k] = v;
        }
    }
    Ok(f)
}

/// Element stresses at the element's nodes, from a **global** element DOF
/// vector.
///
/// `u_e_global` holds the `3 · n_nodes` element DOFs in
/// `3 * local_node + d` order with `d` in `[ux, uy, uz]` — the same order
/// [`element_global_stiffness`] uses, so it is the slice of a
/// [`FrameAnalysisResult3D`](crate::FrameAnalysisResult3D) displacement
/// vector gathered at a solid element's nodes (translations only).
///
/// `Tet4` is constant-strain: all four nodal samples are identical.  `Hex8`
/// stresses are evaluated at the eight 2×2×2 Gauss points and trilinearly
/// extrapolated to the nodes.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if `u_e_global` does not have exactly
/// `3 · n_nodes` components; [`FemError::InvalidModel`] for degenerate
/// geometry.
pub fn element_stress_global(
    elem: &SolidElement,
    coords: &[[f64; 3]],
    u_e_global: &[f64],
) -> Result<SolidElementStress, FemError> {
    let dim = 3 * elem.n_nodes();
    if u_e_global.len() != dim {
        return Err(FemError::InvalidInput(format!(
            "solid element DOF vector must have {dim} components, got {}",
            u_e_global.len()
        )));
    }
    let d = elem.material().d_matrix();
    match elem {
        SolidElement::Tet4 { .. } => {
            let (b, _) = tet4_b(coords)?;
            let s = stress_from_strain(&d, &strain_from_b(&b, 12, u_e_global));
            Ok(SolidElementStress { nodes: vec![s; 4] })
        }
        SolidElement::Hex8 { .. } => {
            // Gauss-point stresses in HEX_SIGNS order.
            let mut s_gp = [SolidStress {
                xx: 0.0,
                yy: 0.0,
                zz: 0.0,
                xy: 0.0,
                yz: 0.0,
                zx: 0.0,
            }; 8];
            for (idx, &[sx, sy, sz]) in HEX_SIGNS.iter().enumerate() {
                let (b, _) = hex8_b(coords, G * sx, G * sy, G * sz)?;
                s_gp[idx] = stress_from_strain(&d, &strain_from_b(&b, 24, u_e_global));
            }
            // Trilinear extrapolation from the 2×2×2 Gauss grid to each node.
            let mut nodes = Vec::with_capacity(8);
            for &[sx, sy, sz] in &HEX_SIGNS {
                let tx = (sx + G) / (2.0 * G);
                let ty = (sy + G) / (2.0 * G);
                let tz = (sz + G) / (2.0 * G);
                let mut acc = SolidStress {
                    xx: 0.0,
                    yy: 0.0,
                    zz: 0.0,
                    xy: 0.0,
                    yz: 0.0,
                    zx: 0.0,
                };
                for (i, &[ax, ay, az]) in HEX_SIGNS.iter().enumerate() {
                    let wx = if ax > 0.0 { tx } else { 1.0 - tx };
                    let wy = if ay > 0.0 { ty } else { 1.0 - ty };
                    let wz = if az > 0.0 { tz } else { 1.0 - tz };
                    let w = wx * wy * wz;
                    acc.xx += w * s_gp[i].xx;
                    acc.yy += w * s_gp[i].yy;
                    acc.zz += w * s_gp[i].zz;
                    acc.xy += w * s_gp[i].xy;
                    acc.yz += w * s_gp[i].yz;
                    acc.zx += w * s_gp[i].zx;
                }
                nodes.push(acc);
            }
            Ok(SolidElementStress { nodes })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> SolidMaterial {
        SolidMaterial::new(200.0e9, 0.3).unwrap()
    }

    /// A single unit-cube Hex8.
    fn unit_hex() -> SolidModel {
        let mut m = SolidModel::new();
        for [x, y, z] in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            m.add_node(x, y, z).unwrap();
        }
        m.add_hex8([0, 1, 2, 3, 4, 5, 6, 7], steel()).unwrap();
        m
    }

    /// A regular `n³` Hex8 mesh over `[0, 1]³`.
    fn hex_mesh(n: usize) -> SolidModel {
        let mut m = SolidModel::new();
        let mut idx = vec![vec![vec![0usize; n + 1]; n + 1]; n + 1];
        for (k, plane) in idx.iter_mut().enumerate() {
            for (j, row) in plane.iter_mut().enumerate() {
                for (i, slot) in row.iter_mut().enumerate() {
                    *slot = m
                        .add_node(
                            i as f64 / n as f64,
                            j as f64 / n as f64,
                            k as f64 / n as f64,
                        )
                        .unwrap();
                }
            }
        }
        for k in 0..n {
            for j in 0..n {
                for i in 0..n {
                    m.add_hex8(
                        [
                            idx[k][j][i],
                            idx[k][j][i + 1],
                            idx[k][j + 1][i + 1],
                            idx[k][j + 1][i],
                            idx[k + 1][j][i],
                            idx[k + 1][j][i + 1],
                            idx[k + 1][j + 1][i + 1],
                            idx[k + 1][j + 1][i],
                        ],
                        steel(),
                    )
                    .unwrap();
                }
            }
        }
        m
    }

    /// A unit cube split into five Tet4s.
    fn unit_tet_cube() -> SolidModel {
        let mut m = SolidModel::new();
        let corners = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        for [x, y, z] in corners {
            m.add_node(x, y, z).unwrap();
        }
        // Five tetrahedra sharing the diagonal 0–6, covering the cube.
        for t in [
            [0, 1, 2, 6],
            [0, 2, 3, 6],
            [0, 3, 7, 6],
            [0, 7, 4, 6],
            [0, 4, 5, 6],
        ] {
            m.add_tet4(t, steel()).unwrap();
        }
        m
    }

    #[test]
    fn hex_stiffness_is_symmetric() {
        let m = unit_hex();
        let elem = &m.elements()[0];
        let coords = m.element_coords(elem);
        let (k, dim) = element_global_stiffness(elem, &coords).unwrap();
        assert_eq!(dim, 24);
        // Exact symmetry after the mirrored accumulation.
        for i in 0..dim {
            for j in 0..dim {
                assert_eq!(k[i * dim + j], k[j * dim + i], "K[{i}][{j}]");
            }
        }
    }

    #[test]
    fn tet_stiffness_is_symmetric() {
        let m = unit_tet_cube();
        let elem = &m.elements()[0];
        let coords = m.element_coords(elem);
        let (k, dim) = element_global_stiffness(elem, &coords).unwrap();
        assert_eq!(dim, 12);
        for i in 0..dim {
            for j in 0..dim {
                assert_eq!(k[i * dim + j], k[j * dim + i], "K[{i}][{j}]");
            }
        }
    }

    /// Hex8 patch test: prescribe a uniform uniaxial strain field on the
    /// boundaries of a single element and recover the exact stress everywhere.
    #[test]
    fn hex8_patch_test_is_exact_for_constant_strain() {
        let e = 200.0e9;
        let nu = 0.3;
        let sigma0 = 5.0e6;
        let exx = sigma0 / e;
        let eyy = -nu * sigma0 / e;
        let ezz = -nu * sigma0 / e;
        let mut m = SolidModel::new();
        for [x, y, z] in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            let n = m.add_node(x, y, z).unwrap();
            // Prescribe the exact displacement field on every node.
            m.prescribe(n, 0, exx * x).unwrap();
            m.prescribe(n, 1, eyy * y).unwrap();
            m.prescribe(n, 2, ezz * z).unwrap();
        }
        m.add_hex8([0, 1, 2, 3, 4, 5, 6, 7], SolidMaterial::new(e, nu).unwrap())
            .unwrap();
        let r = m.solve().unwrap();
        for s in &r.element_stresses[0].nodes {
            assert!(
                (s.xx - sigma0).abs() < 1.0,
                "σxx={} expected {sigma0}",
                s.xx
            );
            assert!(s.yy.abs() < 1.0, "σyy={}", s.yy);
            assert!(s.zz.abs() < 1.0, "σzz={}", s.zz);
            assert!(s.xy.abs() < 1.0 && s.yz.abs() < 1.0 && s.zx.abs() < 1.0);
        }
    }

    /// Tet4 patch test: a single tetrahedron reproduces a uniform strain field.
    #[test]
    fn tet4_patch_test_is_exact_for_constant_strain() {
        let e = 1000.0;
        let nu = 0.25;
        let exx = 1.0e-3;
        let eyy = -nu * exx;
        let ezz = -nu * exx;
        let mut m = SolidModel::new();
        for [x, y, z] in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ] {
            let n = m.add_node(x, y, z).unwrap();
            m.prescribe(n, 0, exx * x).unwrap();
            m.prescribe(n, 1, eyy * y).unwrap();
            m.prescribe(n, 2, ezz * z).unwrap();
        }
        m.add_tet4([0, 1, 2, 3], SolidMaterial::new(e, nu).unwrap())
            .unwrap();
        let r = m.solve().unwrap();
        let expected_xx = e * exx; // σxx = λ(εv) + 2μ εxx; with εyy=εzz=-ν exx → σxx = E exx
        for s in &r.element_stresses[0].nodes {
            assert!(
                (s.xx - expected_xx).abs() < 1e-6 * expected_xx.abs(),
                "σxx={} expected {}",
                s.xx,
                expected_xx
            );
        }
    }

    /// Rigid-body translation is stress free.
    #[test]
    fn rigid_body_translation_is_stress_free() {
        let mut m = unit_hex();
        let t = [1.0e-4, -2.0e-4, 3.0e-4];
        for n in 0..8 {
            m.prescribe(n, 0, t[0]).unwrap();
            m.prescribe(n, 1, t[1]).unwrap();
            m.prescribe(n, 2, t[2]).unwrap();
        }
        let r = m.solve().unwrap();
        for s in &r.element_stresses[0].nodes {
            assert!(
                s.von_mises() < 1e-3,
                "rigid translation should be stress-free"
            );
        }
    }

    /// Uniaxial compression of a single Hex8: fix the `x = 0` face, apply a
    /// uniform pressure via consistent nodal loads on `x = 1`, and confirm the
    /// stresses and the balanced reaction.
    #[test]
    fn hex8_uniaxial_stress_is_uniform() {
        let e = 2000.0;
        let nu = 0.0;
        let sigma = 10.0; // compressive traction magnitude
        let mut m = SolidModel::new();
        let coords = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        for c in coords {
            m.add_node(c[0], c[1], c[2]).unwrap();
        }
        m.add_hex8([0, 1, 2, 3, 4, 5, 6, 7], SolidMaterial::new(e, nu).unwrap())
            .unwrap();
        // Restrain the x = 0 face in x; pin node 0 fully and node 4 laterally to
        // remove the remaining rigid modes. With ν = 0 the lateral strains are
        // zero, so these lateral pins introduce no stress.
        for &n in &[0, 3, 4, 7] {
            m.fix(n, [true, false, false]).unwrap();
        }
        m.fix(0, [false, true, true]).unwrap();
        m.fix(4, [false, true, false]).unwrap();
        // Uniform traction σ over the x = 1 face (4 nodes): σ/4 each, inward.
        for &n in &[1, 2, 5, 6] {
            m.nodal_load(n, -sigma / 4.0, 0.0, 0.0).unwrap();
        }
        let r = m.solve().unwrap();
        for s in &r.element_stresses[0].nodes {
            assert!(
                (s.xx + sigma).abs() < 1e-6 * sigma,
                "σxx={} expected {}",
                s.xx,
                -sigma
            );
            assert!(s.yy.abs() < 1e-6 && s.zz.abs() < 1e-6);
        }
        assert!(r.is_balanced(1e-9));
    }

    /// A 2³ Hex8 mesh solves, balances, and yields a positive von Mises value.
    #[test]
    fn hex_mesh_solves_and_balances() {
        let mut m = hex_mesh(2);
        // Remove the six rigid modes: fix z over the whole z = 0 plane, then pin
        // two nodes to kill the remaining translation/rotation modes.
        // node index: idx[k][j][i] = k*9 + j*3 + i.
        for j in 0..=2 {
            for i in 0..=2 {
                m.fix(j * 3 + i, [false, false, true]).unwrap();
            }
        }
        m.fix(0, [true, true, true]).unwrap();
        m.fix(1, [false, true, false]).unwrap();
        // Load the top far corner.
        m.nodal_load(26, 100.0, -50.0, -30.0).unwrap();
        let r = m.solve().unwrap();
        assert_eq!(r.displacements.len(), 27);
        assert!(r.is_balanced(1e-9));
        assert!(r.max_von_mises() > 0.0);
    }

    /// Degenerate and malformed models are rejected, not panicked.
    #[test]
    fn invalid_models_are_rejected() {
        let mut m = SolidModel::new();
        assert!(m.solve().is_err(), "empty model must fail");

        let mut m = SolidModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(2.0, 0.0, 0.0).unwrap();
        let d = m.add_node(3.0, 0.0, 0.0).unwrap();
        m.add_tet4([a, b, c, d], steel()).unwrap();
        for n in 0..4 {
            m.fix(n, [true, true, true]).unwrap();
        }
        assert!(m.solve().is_err(), "flat tetrahedron must fail");

        let mut m = SolidModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 1.0, 0.0).unwrap();
        let d = m.add_node(0.0, 0.0, 1.0).unwrap();
        assert!(m.add_tet4([a, b, c, 99], steel()).is_err());
        assert!(m.add_tet4([a, b, c, a], steel()).is_err());
        let _ = d;
    }

    #[test]
    fn material_is_validated() {
        assert!(SolidMaterial::new(0.0, 0.3).is_err());
        assert!(SolidMaterial::new(-1.0, 0.3).is_err());
        assert!(SolidMaterial::new(f64::NAN, 0.3).is_err());
        assert!(SolidMaterial::new(1.0, 0.5).is_err());
        assert!(SolidMaterial::new(1.0, -1.0).is_err());
        assert!(SolidMaterial::new(1.0, 0.3).is_ok());
    }

    /// Hex8 and Tet4 meshes of the same cube agree on the total reaction.
    #[test]
    fn hex_and_tet_meshes_agree_on_total_reaction() {
        // Restrain three faces' worth of nodes and pull one corner; compare
        // total reactions (should equal the applied load).
        let build = |hex: bool| -> SolidAnalysisResult {
            let mut m = if hex { unit_hex() } else { unit_tet_cube() };
            // Fix the whole x=0 face fully for a determinate reaction.
            let x0_nodes: Vec<usize> = m
                .nodes()
                .iter()
                .enumerate()
                .filter(|(_, p)| p[0].abs() < 1e-12)
                .map(|(i, _)| i)
                .collect();
            for n in x0_nodes {
                m.fix(n, [true, true, true]).unwrap();
            }
            // Load the far corner (1,1,1).
            let corner = m
                .nodes()
                .iter()
                .position(|p| {
                    (p[0] - 1.0).abs() < 1e-12
                        && (p[1] - 1.0).abs() < 1e-12
                        && (p[2] - 1.0).abs() < 1e-12
                })
                .unwrap();
            m.nodal_load(corner, 100.0, -25.0, 40.0).unwrap();
            m.solve().unwrap()
        };
        let rh = build(true);
        let rt = build(false);
        assert!(rh.is_balanced(1e-9), "Hex8 must balance");
        assert!(rt.is_balanced(1e-9), "Tet4 must balance");
        let (sh, st) = (rh.total_reaction(), rt.total_reaction());
        for i in 0..3 {
            assert!((sh[i] + rh.total_load[i]).abs() < 1e-9 * 100.0);
            assert!((st[i] + rt.total_load[i]).abs() < 1e-9 * 100.0);
        }
    }

    // -----------------------------------------------------------------------
    // Public element-level API (mixed assembly into FrameModel3D)
    // -----------------------------------------------------------------------

    /// A single Tet4: nodes (0,0,0), (1,0,0), (0,1,0), (0,0,1).
    fn unit_tet() -> (SolidElement, Vec<[f64; 3]>) {
        let elem = SolidElement::Tet4 {
            nodes: [0, 1, 2, 3],
            material: steel(),
        };
        let coords = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        (elem, coords)
    }

    #[test]
    fn public_stiffness_matches_model_assembly() {
        // The public element API returns exactly the block the model scatters:
        // a 12×12 row-major matrix in `3*local_node + d` order.
        let (elem, coords) = unit_tet();
        let (k, dim) = element_global_stiffness(&elem, &coords).unwrap();
        assert_eq!(dim, 12);
        assert_eq!(k.len(), 144);
        for i in 0..dim {
            for j in 0..dim {
                assert_eq!(k[i * dim + j], k[j * dim + i], "K[{i}][{j}]");
            }
        }
        // Rigid translation must be in the null space of the block.
        for d in 0..3 {
            for i in 0..dim {
                let mut row = 0.0;
                for j in 0..dim {
                    if j % 3 == d {
                        row += k[i * dim + j];
                    }
                }
                assert!(row.abs() < 1e-6 * k[i * dim + i].abs().max(1.0), "row {i}");
            }
        }
    }

    #[test]
    fn body_load_is_statically_equivalent_to_the_resultant() {
        // Hex8: the consistent nodal loads of a uniform body force sum to
        // magnitude·V·direction and carry the moment of the centroid resultant.
        let m = unit_hex();
        let elem = &m.elements()[0];
        let coords = m.element_coords(elem);
        let dir = {
            let d: [f64; 3] = [0.2672612419124244, 0.5345224838248488, 0.8017837257242732]; // unit
            let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            [d[0] / n, d[1] / n, d[2] / n]
        };
        let mag = 7.5e3;
        let f = element_body_load(elem, &coords, dir, mag).unwrap();
        assert_eq!(f.len(), 24);

        let mut sum = [0.0; 3];
        let mut moment = [0.0; 3];
        for i in 0..8 {
            let p = coords[i];
            for k in 0..3 {
                sum[k] += f[3 * i + k];
            }
            // r × f
            moment[0] += p[1] * f[3 * i + 2] - p[2] * f[3 * i + 1];
            moment[1] += p[2] * f[3 * i + 0] - p[0] * f[3 * i + 2];
            moment[2] += p[0] * f[3 * i + 1] - p[1] * f[3 * i + 0];
        }
        for k in 0..3 {
            assert!(
                (sum[k] - mag * dir[k]).abs() <= 1e-9 * mag,
                "resultant component {k}: {} vs {}",
                sum[k],
                mag * dir[k]
            );
        }
        // Centroid of the unit cube at (0.5, 0.5, 0.5), volume 1.
        let expected = [
            0.5 * mag * dir[2] - 0.5 * mag * dir[1],
            0.5 * mag * dir[0] - 0.5 * mag * dir[2],
            0.5 * mag * dir[1] - 0.5 * mag * dir[0],
        ];
        for k in 0..3 {
            assert!(
                (moment[k] - expected[k]).abs() <= 1e-9 * mag,
                "moment component {k}: {} vs {}",
                moment[k],
                expected[k]
            );
        }

        // Tet4: one-point rule gives exactly V/4 per node.
        let (tet, tcoords) = unit_tet();
        let ft = element_body_load(&tet, &tcoords, dir, mag).unwrap();
        let vol = 1.0 / 6.0;
        for i in 0..4 {
            for k in 0..3 {
                assert!(
                    (ft[3 * i + k] - mag * dir[k] * vol / 4.0).abs() <= 1e-9 * mag * vol,
                    "tet node {i} axis {k}"
                );
            }
        }
    }

    #[test]
    fn body_load_rejects_non_finite_input() {
        let (elem, coords) = unit_tet();
        assert!(element_body_load(&elem, &coords, [1.0, 0.0, 0.0], f64::NAN).is_err());
        assert!(element_body_load(&elem, &coords, [f64::NAN, 0.0, 0.0], 1.0).is_err());
        assert!(element_body_load(&elem, &coords, [1.0, 0.0, 0.0], f64::INFINITY).is_err());
    }

    #[test]
    fn stress_global_validates_length() {
        let (elem, coords) = unit_tet();
        let u = vec![0.0; 12];
        assert!(element_stress_global(&elem, &coords, &u).is_ok());
        assert!(element_stress_global(&elem, &coords, &u[..11]).is_err());
        assert!(element_stress_global(&elem, &coords, &[0.0; 24]).is_err());
    }

    #[test]
    fn geometry_validation_rejects_inverted_and_degenerate() {
        let mat = steel();
        // Inverted Tet4: swap two nodes of the unit tet (negative volume).
        // `coords` is in element order, so the swap shows up as swapped
        // coordinates 1 and 2.
        let inverted = SolidElement::Tet4 {
            nodes: [0, 2, 1, 3],
            material: mat,
        };
        let coords = vec![
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let err = validate_element_geometry(&inverted, &coords).unwrap_err();
        assert!(err.to_string().contains("volume"), "{err}");

        // Flat (coplanar) Tet4.
        let flat = SolidElement::Tet4 {
            nodes: [0, 1, 2, 3],
            material: mat,
        };
        let flat_coords = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ];
        assert!(validate_element_geometry(&flat, &flat_coords).is_err());

        // Inverted Hex8: reverse the top face node order.
        let m = unit_hex();
        let hex_elem = &m.elements()[0];
        assert!(validate_element_geometry(hex_elem, &m.element_coords(hex_elem)).is_ok());
        let mut bad = m.element_coords(hex_elem);
        bad.swap(4, 7);
        bad.swap(5, 6);
        assert!(validate_element_geometry(hex_elem, &bad).is_err());
    }

    #[test]
    fn solid_principal_stresses_diagonal() {
        let s = SolidStress { xx: 3.0, yy: 1.0, zz: -2.0, xy: 0.0, yz: 0.0, zx: 0.0 };
        let [s1, s2, s3] = s.principal_stresses();
        assert!((s1 - 3.0).abs() < 1e-12);
        assert!((s2 - 1.0).abs() < 1e-12);
        assert!((s3 - (-2.0)).abs() < 1e-12);
    }

    #[test]
    fn solid_principal_stresses_with_shear() {
        let s = SolidStress { xx: 1.0, yy: 1.0, zz: 1.0, xy: 2.0, yz: 0.0, zx: 0.0 };
        let [s1, s2, s3] = s.principal_stresses();
        assert!(s1 >= s2 && s2 >= s3, "principal stresses must be sorted descending");
        let trace = s1 + s2 + s3;
        assert!((trace - 3.0).abs() < 1e-10, "trace must be preserved");
    }

    #[test]
    fn solid_principal_stresses_hydrostatic() {
        let s = SolidStress { xx: 5.0, yy: 5.0, zz: 5.0, xy: 0.0, yz: 0.0, zx: 0.0 };
        let [s1, s2, s3] = s.principal_stresses();
        assert!((s1 - 5.0).abs() < 1e-12);
        assert!((s2 - 5.0).abs() < 1e-12);
        assert!((s3 - 5.0).abs() < 1e-12);
    }
}
