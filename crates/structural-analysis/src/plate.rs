//! Linear-static **plate bending** analysis: a 4-node quadrilateral
//! Mindlin–Reissner plate element.
//!
//! The element carries three DOF per node — the transverse deflection `w` and
//! the two independent normal rotations `φx`, `φy` — which allows transverse
//! shear deformation and makes it valid for both thin and moderately thick
//! plates.
//!
//! ## Element technology
//!
//! This is a **selective reduced-integration** (SRI) Mindlin `Q4`:
//!
//! - **Bending** is integrated with the full 2×2 Gauss rule.
//! - **Transverse shear** is integrated at the element centre only (1×1).
//!
//! The reduced shear integration removes the transverse-shear locking that
//! would otherwise make a bilinear Mindlin element far too stiff as the plate
//! becomes thin.  For *supported* plates (the usual case, and all the cases
//! exercised below) the boundary conditions suppress the single spurious
//! bending/shear "hourglass" mode that a 1-point shear rule can otherwise
//! admit, so the element is stable and converges to the classical thin-plate
//! solutions.
//!
//! ## Scope
//!
//! - **Kinematics**: Reissner–Mindlin (first-order shear deformation).
//! - **Analysis**: linear static; the plate lies in the global `xy`-plane and
//!   deflects in `z`.
//! - **Material**: isotropic linear-elastic with a shear correction factor
//!   (`5/6` by default).
//! - **Loads**: nodal transverse forces and nodal moments.
//! - **Results**: nodal `w`, `φx`, `φy`; per-node bending moments `Mx`, `My`,
//!   `Mxy` and (constant) shear resultants `Qx`, `Qy`.
//!
//! ## Conventions
//!
//! - Global DOF: `[w, φx, φy]` per node; `dof(node, d) = 3*node + d`.
//! - Kinematics: `u = z·φx`, `v = z·φy`;
//!   `κ = [φx,x, φy,y, φx,y + φy,x]`,
//!   `γ = [w,x + φx, w,y + φy]`.
//! - Node order: counter-clockwise `(-1,-1)`, `(1,-1)`, `(1,1)`, `(-1,1)`.
//! - Reactions follow `R = K·u − f`.

use crate::beam_fem::FemError;
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// `1/√3` — the 2-point Gauss abscissa.
const G: f64 = 0.577_350_269_189_625_7;

/// Default transverse-shear correction factor for a rectangular section.
pub const DEFAULT_SHEAR_CORRECTION: f64 = 5.0 / 6.0;

/// Isotropic linear-elastic material for a plate element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateMaterial {
    e: f64,
    nu: f64,
}

impl PlateMaterial {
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

    /// Plate flexural rigidity `D = E t³ / (12 (1 − ν²))`.
    pub fn flexural_rigidity(&self, thickness: f64) -> f64 {
        self.e * thickness.powi(3) / (12.0 * (1.0 - self.nu * self.nu))
    }
}

/// A 4-node quadrilateral Mindlin–Reissner plate element.
#[derive(Debug, Clone, Copy)]
pub struct PlateElement {
    /// Node indices, counter-clockwise from `(-1,-1)`.
    pub nodes: [usize; 4],
    /// Isotropic material.
    pub material: PlateMaterial,
    /// Plate thickness.
    pub thickness: f64,
    /// Transverse-shear correction factor (default `5/6`).
    pub shear_correction: f64,
}

impl PlateElement {
    /// Bending constitutive matrix `D_b = (t³/12) · Cb` (3×3).
    fn d_bending(&self) -> [[f64; 3]; 3] {
        let (e, nu) = (self.material.e, self.material.nu);
        let f = e / (1.0 - nu * nu) * self.thickness.powi(3) / 12.0;
        [
            [f, f * nu, 0.0],
            [f * nu, f, 0.0],
            [0.0, 0.0, f * (1.0 - nu) / 2.0],
        ]
    }

    /// Shear constitutive matrix `D_s = κ G t · I` (2×2).
    fn d_shear(&self) -> [[f64; 2]; 2] {
        let g = self.material.e / (2.0 * (1.0 + self.material.nu));
        let s = self.shear_correction * g * self.thickness;
        [[s, 0.0], [0.0, s]]
    }
}

/// Bending moments and shear resultants at a point of a plate element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateStress {
    /// Bending moment `Mx` (per unit length).
    pub mx: f64,
    /// Bending moment `My`.
    pub my: f64,
    /// Twisting moment `Mxy`.
    pub mxy: f64,
    /// Transverse shear `Qx`.
    pub qx: f64,
    /// Transverse shear `Qy`.
    pub qy: f64,
}

/// Bending/shear field for one element, one sample per element node.
#[derive(Debug, Clone)]
pub struct PlateElementStress {
    /// One stress sample per element node (element node order).
    pub nodes: Vec<PlateStress>,
}

impl PlateElementStress {
    /// Largest absolute bending moment over the element's nodes.
    pub fn max_abs_moment(&self) -> f64 {
        self.nodes
            .iter()
            .map(|s| s.mx.abs().max(s.my.abs()).max(s.mxy.abs()))
            .fold(0.0_f64, f64::max)
    }
}

/// The result of a plate solve.
#[derive(Debug, Clone)]
pub struct PlateAnalysisResult {
    /// Nodal DOF `[w, φx, φy]`.
    pub displacements: Vec<[f64; 3]>,
    /// Nodal reactions `[Rw, Mx, My]` (`K·u − f`).
    pub reactions: Vec<[f64; 3]>,
    /// Per-element nodal moments/shears (model element order).
    pub stresses: Vec<PlateElementStress>,
    /// Total applied load `[ΣFz, ΣMx, ΣMy]`.
    pub total_load: [f64; 3],
    /// Name of the linear solver that produced the solution.
    pub solver_name: String,
}

impl PlateAnalysisResult {
    /// Transverse deflection at `node`, if it exists.
    pub fn deflection(&self, node: usize) -> Option<f64> {
        self.displacements.get(node).map(|d| d[0])
    }

    /// Full DOF vector at `node`, if it exists.
    pub fn displacement(&self, node: usize) -> Option<[f64; 3]> {
        self.displacements.get(node).copied()
    }

    /// Reaction at `node`, if it exists.
    pub fn reaction(&self, node: usize) -> Option<[f64; 3]> {
        self.reactions.get(node).copied()
    }

    /// Total reaction `[ΣFz, ΣMx, ΣMy]`.
    pub fn total_reaction(&self) -> [f64; 3] {
        self.reactions
            .iter()
            .fold([0.0; 3], |a, r| [a[0] + r[0], a[1] + r[1], a[2] + r[2]])
    }

    /// Largest absolute deflection in the model.
    pub fn max_abs_deflection(&self) -> f64 {
        self.displacements
            .iter()
            .map(|d| d[0].abs())
            .fold(0.0_f64, f64::max)
    }

    /// Whether global transverse equilibrium holds: `ΣRz + ΣFz ≈ 0`.
    pub fn is_balanced(&self, tol: f64) -> bool {
        let r = self.total_reaction();
        let scale = self.total_load[0].abs().max(1.0);
        (r[0] + self.total_load[0]).abs() <= tol * scale
    }
}

/// A plate-bending model (plate in the global `xy`-plane).
#[derive(Debug, Clone)]
pub struct PlateModel {
    nodes: Vec<[f64; 2]>,
    elements: Vec<PlateElement>,
    /// Per node, per DOF: `None` = free, `Some(v)` = prescribed.
    restraints: Vec<[Option<f64>; 3]>,
    loads: Vec<[f64; 3]>,
    /// `(element_index, pressure)` — uniform normal pressure (positive = +z).
    element_pressure_loads: Vec<(usize, f64)>,
    solver: SolverSelection,
}

impl Default for PlateModel {
    fn default() -> Self {
        Self::new()
    }
}

impl PlateModel {
    /// Create an empty model.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            elements: Vec::new(),
            restraints: Vec::new(),
            loads: Vec::new(),
            element_pressure_loads: Vec::new(),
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
    pub fn elements(&self) -> &[PlateElement] {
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
        self.restraints.push([None, None, None]);
        self.loads.push([0.0; 3]);
        Ok(self.nodes.len() - 1)
    }

    /// Add a plate element with the default shear correction (`5/6`).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if a node index is out of range or the four
    /// indices are not distinct; [`FemError::InvalidInput`] if `thickness` is
    /// not finite and positive.
    pub fn add_quad4(
        &mut self,
        nodes: [usize; 4],
        material: PlateMaterial,
        thickness: f64,
    ) -> Result<usize, FemError> {
        self.add_quad4_with_shear(nodes, material, thickness, DEFAULT_SHEAR_CORRECTION)
    }

    /// Add a plate element with an explicit shear correction factor.
    ///
    /// # Errors
    ///
    /// As [`PlateModel::add_quad4`], plus
    /// [`FemError::InvalidInput`] if `shear_correction` is not finite and
    /// positive.
    pub fn add_quad4_with_shear(
        &mut self,
        nodes: [usize; 4],
        material: PlateMaterial,
        thickness: f64,
        shear_correction: f64,
    ) -> Result<usize, FemError> {
        if !thickness.is_finite() || thickness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "plate thickness must be finite and positive, got {thickness}"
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
        self.elements.push(PlateElement {
            nodes,
            material,
            thickness,
            shear_correction,
        });
        Ok(self.elements.len() - 1)
    }

    /// Fix (restrain to zero) the given DOF of a node (`0`=w, `1`=φx, `2`=φy).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range.
    pub fn fix(&mut self, node: usize, dofs: [bool; 3]) -> Result<(), FemError> {
        let r = self
            .restraints
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        for (d, fixed) in dofs.iter().enumerate() {
            if *fixed {
                r[d] = Some(0.0);
            }
        }
        Ok(())
    }

    /// Prescribe a non-zero DOF value at `node`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if `dof > 2` or `value` is not finite.
    pub fn prescribe(&mut self, node: usize, dof: usize, value: f64) -> Result<(), FemError> {
        if dof > 2 {
            return Err(FemError::InvalidInput(format!(
                "dof must be 0 (w), 1 (φx) or 2 (φy), got {dof}"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "prescribed value must be finite, got {value}"
            )));
        }
        let r = self
            .restraints
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        r[dof] = Some(value);
        Ok(())
    }

    /// Add a nodal load `[Fz, Mx, My]`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if a component is not finite.
    pub fn nodal_load(&mut self, node: usize, fz: f64, mx: f64, my: f64) -> Result<(), FemError> {
        if !fz.is_finite() || !mx.is_finite() || !my.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "nodal load must be finite, got ({fz}, {mx}, {my})"
            )));
        }
        let l = self
            .loads
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        l[0] += fz;
        l[1] += mx;
        l[2] += my;
        Ok(())
    }

    /// Add a uniform normal pressure (positive = +z) to an element.
    ///
    /// The pressure is converted to consistent nodal forces via 2×2 Gauss
    /// integration of the shape functions at solve time. Multiple calls on
    /// the same element accumulate.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if `pressure` is not finite;
    /// [`FemError::InvalidModel`] if `element` is out of range.
    pub fn element_pressure(&mut self, element: usize, pressure: f64) -> Result<(), FemError> {
        if !pressure.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "pressure must be finite, got {pressure}"
            )));
        }
        if element >= self.elements.len() {
            return Err(FemError::InvalidModel(format!(
                "element {element} does not exist ({} elements)",
                self.elements.len()
            )));
        }
        self.element_pressure_loads.push((element, pressure));
        Ok(())
    }

    fn element_coords(&self, elem: &PlateElement) -> Vec<[f64; 2]> {
        elem.nodes.iter().map(|&n| self.nodes[n]).collect()
    }

    fn element_dofs(&self, elem: &PlateElement) -> Vec<usize> {
        elem.nodes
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
    pub fn solve(&self) -> Result<PlateAnalysisResult, FemError> {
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
            let (ke, dim) = element_stiffness(elem, &coords)?;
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

        // Consistent nodal forces from element pressure loads (2×2 Gauss).
        let mut total_pressure = 0.0;
        for &(elem_idx, q) in &self.element_pressure_loads {
            let elem = &self.elements[elem_idx];
            let coords = self.element_coords(elem);
            for &(xi, eta) in &[(-G, -G), (G, -G), (G, G), (-G, G)] {
                let (n, _, det) = quad4_shape(&coords, xi, eta)?;
                for i in 0..4 {
                    let node = elem.nodes[i];
                    f_global[3 * node] += q * n[i] * det;
                }
                total_pressure += q * det;
            }
        }

        let total_load = {
            let nodal = self
                .loads
                .iter()
                .fold([0.0; 3], |a, l| [a[0] + l[0], a[1] + l[1], a[2] + l[2]]);
            [nodal[0] + total_pressure, nodal[1], nodal[2]]
        };

        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for node in 0..self.nodes.len() {
            for dof in 0..3 {
                let g = 3 * node + dof;
                if self.restraints[node][dof].is_none() {
                    global_to_free[g] = Some(free_to_global.len());
                    free_to_global.push(g);
                }
            }
        }
        let n_free = free_to_global.len();

        let mut u_global = vec![0.0; n_dof];
        for node in 0..self.nodes.len() {
            for dof in 0..3 {
                if let Some(v) = self.restraints[node][dof] {
                    u_global[3 * node + dof] = v;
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

        let mut stresses = Vec::with_capacity(self.elements.len());
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let dofs = self.element_dofs(elem);
            let u_e: Vec<f64> = dofs.iter().map(|&g| u_global[g]).collect();
            stresses.push(element_stress(elem, &coords, &u_e)?);
        }

        Ok(PlateAnalysisResult {
            displacements,
            reactions,
            stresses,
            total_load,
            solver_name,
        })
    }
}

// ---------------------------------------------------------------------------
// Element formulation
// ---------------------------------------------------------------------------

/// Q4 shape functions and physical derivatives at `(ξ, η)` plus `det J`.
fn quad4_shape(
    coords: &[[f64; 2]],
    xi: f64,
    eta: f64,
) -> Result<([f64; 4], [[f64; 2]; 4], f64), FemError> {
    let signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let mut n = [0.0; 4];
    let mut dn = [[0.0; 2]; 4];
    let mut dx = [0.0; 4];
    let mut dy = [0.0; 4];
    for i in 0..4 {
        let (sx, sy) = signs[i];
        n[i] = 0.25 * (1.0 + sx * xi) * (1.0 + sy * eta);
        dn[i][0] = 0.25 * sx * (1.0 + sy * eta);
        dn[i][1] = 0.25 * sy * (1.0 + sx * xi);
    }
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
            "degenerate plate element (non-positive Jacobian)".to_string(),
        ));
    }
    let inv_det = 1.0 / det;
    for i in 0..4 {
        dx[i] = (j[1][1] * dn[i][0] - j[0][1] * dn[i][1]) * inv_det;
        dy[i] = (-j[1][0] * dn[i][0] + j[0][0] * dn[i][1]) * inv_det;
    }
    Ok((
        n,
        [
            [dx[0], dy[0]],
            [dx[1], dy[1]],
            [dx[2], dy[2]],
            [dx[3], dy[3]],
        ],
        det,
    ))
}

/// Bending `B` (3×12) at `(ξ, η)`. DOF order per node: `[w, φx, φy]`.
fn bending_b(coords: &[[f64; 2]], xi: f64, eta: f64) -> Result<([[f64; 12]; 3], f64), FemError> {
    let (_, dn, det) = quad4_shape(coords, xi, eta)?;
    let mut b = [[0.0; 12]; 3];
    for i in 0..4 {
        let (dndx, dndy) = (dn[i][0], dn[i][1]);
        let (cx, cy) = (3 * i + 1, 3 * i + 2); // φx, φy columns
        b[0][cx] = dndx; // κxx = φx,x
        b[1][cy] = dndy; // κyy = φy,y
        b[2][cx] = dndy; // κxy = φx,y + φy,x
        b[2][cy] = dndx;
    }
    Ok((b, det))
}

/// Transverse-shear `B` (2×12) at `(ξ, η)`.
fn shear_b(coords: &[[f64; 2]], xi: f64, eta: f64) -> Result<([[f64; 12]; 2], f64), FemError> {
    let (n, dn, det) = quad4_shape(coords, xi, eta)?;
    let mut b = [[0.0; 12]; 2];
    for i in 0..4 {
        let cw = 3 * i;
        let (cx, cy) = (3 * i + 1, 3 * i + 2);
        b[0][cw] = dn[i][0]; // γxz = w,x + φx
        b[0][cx] = n[i];
        b[1][cw] = dn[i][1]; // γyz = w,y + φy
        b[1][cy] = n[i];
    }
    Ok((b, det))
}

fn accumulate(k: &mut [f64], dim: usize, b: &[f64], d: &[f64], nrows: usize, factor: f64) {
    // b is nrows × dim row-major, d is nrows × nrows row-major.
    for i in 0..dim {
        for j in i..dim {
            let mut s = 0.0;
            for a in 0..nrows {
                for c in 0..nrows {
                    s += b[a * dim + i] * d[a * nrows + c] * b[c * dim + j];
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

fn flatten3(m: &[[f64; 3]; 3]) -> [f64; 9] {
    let mut out = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            out[i * 3 + j] = m[i][j];
        }
    }
    out
}

fn flatten2(m: &[[f64; 2]; 2]) -> [f64; 4] {
    [m[0][0], m[0][1], m[1][0], m[1][1]]
}

pub(crate) fn element_stiffness(
    elem: &PlateElement,
    coords: &[[f64; 2]],
) -> Result<(Vec<f64>, usize), FemError> {
    let dim = 12;
    let mut k = vec![0.0; dim * dim];
    let db = flatten3(&elem.d_bending());
    let ds = flatten2(&elem.d_shear());

    // Bending: full 2×2 Gauss.
    for &(xi, eta) in &[(-G, -G), (G, -G), (G, G), (-G, G)] {
        let (b, det) = bending_b(coords, xi, eta)?;
        let bflat: Vec<f64> = b.iter().flatten().copied().collect();
        accumulate(&mut k, dim, &bflat, &db, 3, det);
    }
    // Shear: 1-point (centre), weight 4.
    let (b, det) = shear_b(coords, 0.0, 0.0)?;
    let bflat: Vec<f64> = b.iter().flatten().copied().collect();
    accumulate(&mut k, dim, &bflat, &ds, 2, 4.0 * det);

    Ok((k, dim))
}

/// Moments/shears at the element's nodes.
pub(crate) fn element_stress(
    elem: &PlateElement,
    coords: &[[f64; 2]],
    u_e: &[f64],
) -> Result<PlateElementStress, FemError> {
    let db = elem.d_bending();
    let ds = elem.d_shear();

    // Gauss-point moments (2×2), then bilinear extrapolation to nodes.
    let gauss = [(-G, -G), (G, -G), (-G, G), (G, G)];
    let mut m_gp = [(0.0, 0.0, 0.0); 4];
    for (idx, &(xi, eta)) in gauss.iter().enumerate() {
        let (b, _) = bending_b(coords, xi, eta)?;
        let kappa = apply_b(&b, u_e);
        m_gp[idx] = (
            db[0][0] * kappa[0] + db[0][1] * kappa[1],
            db[1][0] * kappa[0] + db[1][1] * kappa[1],
            db[2][2] * kappa[2],
        );
    }
    // Shear at the centre is constant over the element.
    let (bs, _) = shear_b(coords, 0.0, 0.0)?;
    let gamma = apply_b2(&bs, u_e);
    let qx = ds[0][0] * gamma[0];
    let qy = ds[1][1] * gamma[1];

    let node_signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let mut nodes = Vec::with_capacity(4);
    for (sx, sy) in node_signs {
        let tx = (sx + G) / (2.0 * G);
        let ty = (sy + G) / (2.0 * G);
        // gauss index: 0=(-,-) 1=(+,-) 2=(-,+) 3=(+,+)
        let w = [
            (1.0 - tx) * (1.0 - ty),
            tx * (1.0 - ty),
            (1.0 - tx) * ty,
            tx * ty,
        ];
        let mut mx = 0.0;
        let mut my = 0.0;
        let mut mxy = 0.0;
        for i in 0..4 {
            mx += w[i] * m_gp[i].0;
            my += w[i] * m_gp[i].1;
            mxy += w[i] * m_gp[i].2;
        }
        nodes.push(PlateStress {
            mx,
            my,
            mxy,
            qx,
            qy,
        });
    }
    Ok(PlateElementStress { nodes })
}

fn apply_b(b: &[[f64; 12]; 3], u: &[f64]) -> [f64; 3] {
    let mut out = [0.0; 3];
    for a in 0..3 {
        for i in 0..12 {
            out[a] += b[a][i] * u[i];
        }
    }
    out
}

fn apply_b2(b: &[[f64; 12]; 2], u: &[f64]) -> [f64; 2] {
    let mut out = [0.0; 2];
    for a in 0..2 {
        for i in 0..12 {
            out[a] += b[a][i] * u[i];
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A regular `n × n` plate mesh over `[0, a]²`.
    fn plate_mesh(n: usize, a: f64, t: f64, material: PlateMaterial) -> PlateModel {
        let mut m = PlateModel::new();
        for j in 0..=n {
            for i in 0..=n {
                m.add_node(a * i as f64 / n as f64, a * j as f64 / n as f64)
                    .unwrap();
            }
        }
        for j in 0..n {
            for i in 0..n {
                let n0 = j * (n + 1) + i;
                let n1 = j * (n + 1) + i + 1;
                let n2 = (j + 1) * (n + 1) + i + 1;
                let n3 = (j + 1) * (n + 1) + i;
                m.add_quad4([n0, n1, n2, n3], material, t).unwrap();
            }
        }
        m
    }

    /// Apply a uniform load `q` as consistent nodal forces (`q·A_e/4` per node).
    fn apply_uniform_load(m: &mut PlateModel, q: f64, a: f64, n: usize) {
        let per_node = q * (a / n as f64).powi(2) / 4.0;
        for elem in m.elements().to_vec() {
            for &node in &elem.nodes {
                m.nodal_load(node, per_node, 0.0, 0.0).unwrap();
            }
        }
    }

    fn steel() -> PlateMaterial {
        PlateMaterial::new(200.0e9, 0.3).unwrap()
    }

    #[test]
    fn element_stiffness_is_symmetric() {
        let mut m = PlateModel::new();
        let n0 = m.add_node(0.0, 0.0).unwrap();
        let n1 = m.add_node(2.0, 0.0).unwrap();
        let n2 = m.add_node(2.0, 1.0).unwrap();
        let n3 = m.add_node(0.0, 1.0).unwrap();
        m.add_quad4([n0, n1, n2, n3], steel(), 0.1).unwrap();
        let elem = m.elements()[0];
        let coords: Vec<[f64; 2]> = elem.nodes.iter().map(|&n| m.nodes()[n]).collect();
        let (k, dim) = element_stiffness(&elem, &coords).unwrap();
        assert_eq!(dim, 12);
        for i in 0..dim {
            for j in 0..dim {
                assert_eq!(k[i * dim + j], k[j * dim + i], "K[{i}][{j}]");
            }
        }
    }

    /// A uniform transverse translation is stress free.
    #[test]
    fn rigid_translation_is_stress_free() {
        let mut m = PlateModel::new();
        for [x, y] in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]] {
            let n = m.add_node(x, y).unwrap();
            m.prescribe(n, 0, 0.01).unwrap(); // w = const
            m.prescribe(n, 1, 0.0).unwrap();
            m.prescribe(n, 2, 0.0).unwrap();
        }
        m.add_quad4([0, 1, 2, 3], steel(), 0.1).unwrap();
        let r = m.solve().unwrap();
        for s in &r.stresses[0].nodes {
            assert!(s.mx.abs() < 1e-6 && s.my.abs() < 1e-6 && s.mxy.abs() < 1e-6);
        }
    }

    /// A constant-slope field (`w = -φx·x - φy·y`, constant φx, φy) has zero
    /// curvature and zero shear → zero moments (pure patch test).
    #[test]
    fn constant_slope_patch_is_stress_free() {
        let mut m = PlateModel::new();
        let (px, py) = (1.0e-3, -2.0e-3);
        for [x, y] in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]] {
            let n = m.add_node(x, y).unwrap();
            m.prescribe(n, 0, -(px * x + py * y)).unwrap();
            m.prescribe(n, 1, px).unwrap();
            m.prescribe(n, 2, py).unwrap();
        }
        m.add_quad4([0, 1, 2, 3], steel(), 0.1).unwrap();
        let r = m.solve().unwrap();
        for s in &r.stresses[0].nodes {
            assert!(s.mx.abs() < 1e-3, "Mx={}", s.mx);
            assert!(s.my.abs() < 1e-3);
            assert!(s.mxy.abs() < 1e-3);
            assert!(s.qx.abs() < 1e-3, "Qx={}", s.qx);
            assert!(s.qy.abs() < 1e-3);
        }
    }

    /// Clamped thin square plate under uniform load: centre deflection matches
    /// the classical value `0.00126 q a⁴ / D` to within a few percent.
    #[test]
    fn clamped_square_plate_matches_classical_solution() {
        let (a, t, q) = (1.0, 0.01, 1000.0);
        let mat = steel();
        let n = 8;
        let mut m = plate_mesh(n, a, t, mat);
        // Clamp the whole boundary (w = φx = φy = 0).
        for j in 0..=n {
            for i in 0..=n {
                if i == 0 || i == n || j == 0 || j == n {
                    // node index = j*(n+1) + i
                    m.fix(j * (n + 1) + i, [true, true, true]).unwrap();
                }
            }
        }
        apply_uniform_load(&mut m, q, a, n);
        let r = m.solve().unwrap();
        let center = (n / 2) * (n + 1) + (n / 2);
        let w = r.deflection(center).unwrap();
        let d = mat.flexural_rigidity(t);
        let expected = 0.00126 * q * a.powi(4) / d;
        let rel = (w.abs() - expected).abs() / expected;
        assert!(
            rel < 0.05,
            "clamped centre deflection {} vs classical {expected} (rel {rel})",
            w.abs()
        );
        assert!(r.is_balanced(1e-6));
    }

    /// Simply supported (soft) thin square plate under uniform load: the
    /// centre deflection approaches `0.00406 q a⁴ / D`.
    #[test]
    fn simply_supported_square_plate_matches_classical_solution() {
        let (a, t, q) = (1.0, 0.01, 1000.0);
        let mat = steel();
        let n = 10;
        let mut m = plate_mesh(n, a, t, mat);
        // Soft simple support: only w restrained on the boundary.
        for j in 0..=n {
            for i in 0..=n {
                if i == 0 || i == n || j == 0 || j == n {
                    m.fix(j * (n + 1) + i, [true, false, false]).unwrap();
                }
            }
        }
        apply_uniform_load(&mut m, q, a, n);
        let r = m.solve().unwrap();
        let center = (n / 2) * (n + 1) + (n / 2);
        let w = r.deflection(center).unwrap();
        let d = mat.flexural_rigidity(t);
        let expected = 0.00406 * q * a.powi(4) / d;
        let rel = (w.abs() - expected).abs() / expected;
        assert!(
            rel < 0.05,
            "SS centre deflection {} vs classical {expected} (rel {rel})",
            w.abs()
        );
    }

    /// A thin cantilever plate strip behaves like an Euler–Bernoulli beam in
    /// bending (tip deflection `P L³ / (3 E I)`, `I = b t³ / 12`).
    #[test]
    fn cantilever_strip_matches_beam_theory() {
        let (l, b, t) = (5.0, 1.0, 0.05);
        let e = 200.0e9;
        let mut m = PlateModel::new();
        let nx = 20;
        let ny = 2;
        let mut idx = vec![vec![0usize; ny + 1]; nx + 1];
        for (i, col) in idx.iter_mut().enumerate() {
            for (j, slot) in col.iter_mut().enumerate() {
                *slot = m
                    .add_node(l * i as f64 / nx as f64, b * j as f64 / ny as f64)
                    .unwrap();
            }
        }
        for i in 0..nx {
            for j in 0..ny {
                m.add_quad4(
                    [idx[i][j], idx[i + 1][j], idx[i + 1][j + 1], idx[i][j + 1]],
                    PlateMaterial::new(e, 0.3).unwrap(),
                    t,
                )
                .unwrap();
            }
        }
        // Clamp the root edge (w, φx, φy = 0).
        for j in 0..=ny {
            m.fix(idx[0][j], [true, true, true]).unwrap();
        }
        // Tip load shared over the free-end nodes.
        let p = 100.0;
        for j in 0..=ny {
            m.nodal_load(idx[nx][j], -p / (ny + 1) as f64, 0.0, 0.0)
                .unwrap();
        }
        let r = m.solve().unwrap();
        // Tip deflection averaged over the free edge.
        let mut tip = 0.0;
        for j in 0..=ny {
            tip += r.deflection(idx[nx][j]).unwrap();
        }
        tip /= (ny + 1) as f64;
        let inertia = b * t.powi(3) / 12.0;
        let delta = p * l.powi(3) / (3.0 * e * inertia);
        let rel = (tip.abs() - delta).abs() / delta;
        assert!(rel < 0.05, "tip {} vs beam {delta} (rel {rel})", tip.abs());
    }

    #[test]
    fn invalid_models_are_rejected() {
        let mut m = PlateModel::new();
        assert!(m.solve().is_err(), "empty model must fail");

        let mut m = PlateModel::new();
        let a = m.add_node(0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0).unwrap();
        let c = m.add_node(1.0, 1.0).unwrap();
        assert!(m.add_quad4([a, b, c, 99], steel(), 0.1).is_err());
        assert!(m.add_quad4([a, b, c, a], steel(), 0.1).is_err());
        assert!(m.add_quad4([a, b, c, 0], steel(), 0.0).is_err());
        assert!(
            m.add_quad4_with_shear([a, b, c, 0], steel(), 0.1, -1.0)
                .is_err()
        );

        assert!(PlateMaterial::new(0.0, 0.3).is_err());
        assert!(PlateMaterial::new(1.0, 0.5).is_err());
        assert!(PlateMaterial::new(1.0, -1.0).is_err());
        assert!(PlateMaterial::new(f64::NAN, 0.3).is_err());
    }
}
