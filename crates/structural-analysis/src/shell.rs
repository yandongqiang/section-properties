//! Linear-static **shell** analysis: a general 4-node flat shell element.
//!
//! The element combines a **membrane** part (plane stress, reusing
//! [`crate::plane`]) with a **plate-bending** part (Mindlin–Reissner, reusing
//! [`crate::plate`]) in the element's own local plane, then rotates the result
//! into the global frame.  It carries **six DOF per node** —
//! `[ux, uy, uz, rx, ry, rz]` — so a mesh of these elements can model folded
//! plates and general three-dimensional shells.
//!
//! ## Element technology
//!
//! - **Membrane**: `Q4` plane-stress isoparametric quadrilateral (2×2 Gauss).
//! - **Bending**: `Q4` Mindlin–Reissner plate with selective reduced
//!   integration (2×2 bending, 1-point shear).
//! - **Drilling** (`rz`): the flat-shell drilling rotation is uncoupled from
//!   both membrane and bending, so a small artificial stiffness is added to
//!   regularise the assembled system.  It is scaled from the in-plane shear
//!   modulus (`1e-3 · G · t · A`) — large enough to keep the matrix
//!   non-singular, small enough not to pollute real deformation.
//!
//! ## Conventions
//!
//! - Global DOF: `[ux, uy, uz, rx, ry, rz]` per node; `dof(node, d) = 6*node + d`.
//! - Local frame: `x` along node 0 → 1, `z` normal to the element, `y = z × x`.
//! - Node order: counter-clockwise, viewed from the positive local normal.
//! - Rotations are small-rotation **vector** components (about the local axes).
//! - Reactions follow `R = K·u − f`.
//!
//! ## Scope
//!
//! Linear static, isotropic linear-elastic material, small displacement.  The
//! element is flat (constructed in its mean plane); strongly warped
//! quadrilaterals are approximated.  Rigid-link / offset connections,
//! geometric nonlinearity and laminated composites are out of scope.

use crate::beam_fem::FemError;
use crate::plane::{self, PlaneElement, PlaneKind, PlaneMaterial, PlaneStress};
use crate::plate::{self, PlateElement, PlateMaterial, PlateStress};
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// Artificial drilling stiffness factor (relative to `G·t·A`).
const DRILL_FACTOR: f64 = 1.0e-3;

/// DOF per node.
const NDOF: usize = 6;

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// Isotropic linear-elastic material for a shell element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellMaterial {
    e: f64,
    nu: f64,
}

impl ShellMaterial {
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
}

/// A 4-node flat shell element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShellElement {
    /// Node indices, counter-clockwise from the local `(-1,-1)` corner.
    pub nodes: [usize; 4],
    /// Isotropic material.
    pub material: ShellMaterial,
    /// Shell thickness.
    pub thickness: f64,
    /// Transverse-shear correction factor (default `5/6`).
    pub shear_correction: f64,
}

/// Membrane and bending resultants at each of an element's nodes.
#[derive(Debug, Clone)]
pub struct ShellElementStress {
    /// Membrane stress per node (element node order).
    pub membrane: Vec<PlaneStress>,
    /// Bending moments/shears per node (element node order).
    pub bending: Vec<PlateStress>,
}

impl ShellElementStress {
    /// Largest membrane von Mises stress over the element's nodes.
    pub fn max_von_mises(&self) -> f64 {
        self.membrane
            .iter()
            .map(PlaneStress::von_mises)
            .fold(0.0_f64, f64::max)
    }

    /// Largest absolute bending moment over the element's nodes.
    pub fn max_abs_moment(&self) -> f64 {
        self.bending
            .iter()
            .map(|s| s.mx.abs().max(s.my.abs()).max(s.mxy.abs()))
            .fold(0.0_f64, f64::max)
    }
}

/// The result of a shell solve.
#[derive(Debug, Clone)]
pub struct ShellAnalysisResult {
    /// Nodal DOF `[ux, uy, uz, rx, ry, rz]`.
    pub displacements: Vec<[f64; 6]>,
    /// Nodal reactions `[Fx, Fy, Fz, Mx, My, Mz]` (`K·u − f`).
    pub reactions: Vec<[f64; 6]>,
    /// Per-element membrane/bending fields (model element order).
    pub stresses: Vec<ShellElementStress>,
    /// Total applied load `[ΣF, ΣM]`.
    pub total_load: [f64; 6],
    /// Name of the linear solver that produced the solution.
    pub solver_name: String,
}

impl ShellAnalysisResult {
    /// Full DOF vector at `node`, if it exists.
    pub fn displacement(&self, node: usize) -> Option<[f64; 6]> {
        self.displacements.get(node).copied()
    }

    /// Reaction at `node`, if it exists.
    pub fn reaction(&self, node: usize) -> Option<[f64; 6]> {
        self.reactions.get(node).copied()
    }

    /// Total reaction `[ΣF, ΣM]`.
    pub fn total_reaction(&self) -> [f64; 6] {
        self.reactions.iter().fold([0.0; 6], |mut a, r| {
            for k in 0..6 {
                a[k] += r[k];
            }
            a
        })
    }

    /// Largest absolute translational displacement in the model.
    pub fn max_translation(&self) -> f64 {
        self.displacements
            .iter()
            .map(|d| norm([d[0], d[1], d[2]]))
            .fold(0.0_f64, f64::max)
    }

    /// Whether translational equilibrium holds component-wise:
    /// `ΣR + ΣF ≈ 0`.
    pub fn is_balanced(&self, tol: f64) -> bool {
        let r = self.total_reaction();
        for k in 0..3 {
            let s = self.total_load[k].abs().max(1.0);
            if (r[k] + self.total_load[k]).abs() > tol * s {
                return false;
            }
        }
        true
    }
}

/// A flat-shell model.
#[derive(Debug, Clone)]
pub struct ShellModel {
    nodes: Vec<[f64; 3]>,
    elements: Vec<ShellElement>,
    /// Per node, per DOF: `None` = free, `Some(v)` = prescribed.
    restraints: Vec<[Option<f64>; NDOF]>,
    loads: Vec<[f64; NDOF]>,
    solver: SolverSelection,
}

impl Default for ShellModel {
    fn default() -> Self {
        Self::new()
    }
}

impl ShellModel {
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
    pub fn elements(&self) -> &[ShellElement] {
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
    /// [`FemError::InvalidInput`] if a coordinate is not finite.
    pub fn add_node(&mut self, x: f64, y: f64, z: f64) -> Result<usize, FemError> {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "node coordinates must be finite, got ({x}, {y}, {z})"
            )));
        }
        self.nodes.push([x, y, z]);
        self.restraints.push([None; NDOF]);
        self.loads.push([0.0; NDOF]);
        Ok(self.nodes.len() - 1)
    }

    /// Add a flat shell element with the default shear correction (`5/6`).
    ///
    /// # Errors
    ///
    /// See [`ShellModel::add_quad4_with_shear`].
    pub fn add_quad4(
        &mut self,
        nodes: [usize; 4],
        material: ShellMaterial,
        thickness: f64,
    ) -> Result<usize, FemError> {
        self.add_quad4_with_shear(
            nodes,
            material,
            thickness,
            crate::plate::DEFAULT_SHEAR_CORRECTION,
        )
    }

    /// Add a flat shell element with an explicit shear correction factor.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if a node index is out of range or the four
    /// indices are not distinct; [`FemError::InvalidInput`] if `thickness` or
    /// `shear_correction` is not finite and positive.
    pub fn add_quad4_with_shear(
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
        self.elements.push(ShellElement {
            nodes,
            material,
            thickness,
            shear_correction,
        });
        Ok(self.elements.len() - 1)
    }

    /// Fix (restrain to zero) the given DOF of a node
    /// (`[ux, uy, uz, rx, ry, rz]`).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range.
    pub fn fix(&mut self, node: usize, dofs: [bool; NDOF]) -> Result<(), FemError> {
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
    /// [`FemError::InvalidInput`] if `dof > 5` or `value` is not finite.
    pub fn prescribe(&mut self, node: usize, dof: usize, value: f64) -> Result<(), FemError> {
        if dof >= NDOF {
            return Err(FemError::InvalidInput(format!(
                "dof must be 0..=5, got {dof}"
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

    /// Add a nodal load `[Fx, Fy, Fz, Mx, My, Mz]`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if a component is not finite.
    pub fn nodal_load(&mut self, node: usize, load: [f64; NDOF]) -> Result<(), FemError> {
        if load.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(format!(
                "nodal load must be finite, got {load:?}"
            )));
        }
        let l = self
            .loads
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        for k in 0..NDOF {
            l[k] += load[k];
        }
        Ok(())
    }

    fn element_coords(&self, elem: &ShellElement) -> [[f64; 3]; 4] {
        [
            self.nodes[elem.nodes[0]],
            self.nodes[elem.nodes[1]],
            self.nodes[elem.nodes[2]],
            self.nodes[elem.nodes[3]],
        ]
    }

    fn element_dofs(&self, elem: &ShellElement) -> [usize; 24] {
        let mut dofs = [0usize; 24];
        for (i, &n) in elem.nodes.iter().enumerate() {
            for d in 0..NDOF {
                dofs[i * NDOF + d] = NDOF * n + d;
            }
        }
        dofs
    }

    /// Assemble and solve the linear-static system.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty, degenerate, or unsolvable
    /// model; the underlying [`FemError::SolverError`] otherwise.
    pub fn solve(&self) -> Result<ShellAnalysisResult, FemError> {
        if self.nodes.is_empty() {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }
        if self.elements.is_empty() {
            return Err(FemError::InvalidModel("model has no elements".to_string()));
        }
        let n_dof = NDOF * self.nodes.len();

        let mut k = SparseMatrix::new(n_dof);
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let (frame, proj) = local_frame(&coords)?;
            let klocal = local_stiffness(elem, &proj)?;
            let kglobal = rotate_to_global(&klocal, &frame);
            let dofs = self.element_dofs(elem);
            for i in 0..24 {
                for j in 0..24 {
                    k.add(dofs[i], dofs[j], kglobal[i * 24 + j]);
                }
            }
        }
        k.compress();

        let mut f_global = vec![0.0; n_dof];
        for (n, load) in self.loads.iter().enumerate() {
            for d in 0..NDOF {
                f_global[NDOF * n + d] = load[d];
            }
        }
        let total_load = self.loads.iter().fold([0.0; NDOF], |mut a, l| {
            for k in 0..NDOF {
                a[k] += l[k];
            }
            a
        });

        let mut free_to_global = Vec::new();
        let mut global_to_free = vec![None; n_dof];
        for node in 0..self.nodes.len() {
            for dof in 0..NDOF {
                let g = NDOF * node + dof;
                if self.restraints[node][dof].is_none() {
                    global_to_free[g] = Some(free_to_global.len());
                    free_to_global.push(g);
                }
            }
        }
        let n_free = free_to_global.len();

        let mut u_global = vec![0.0; n_dof];
        for node in 0..self.nodes.len() {
            for dof in 0..NDOF {
                if let Some(v) = self.restraints[node][dof] {
                    u_global[NDOF * node + dof] = v;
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
        let reactions: Vec<[f64; NDOF]> = (0..self.nodes.len())
            .map(|n| {
                let mut r = [0.0; NDOF];
                for d in 0..NDOF {
                    r[d] = ku[NDOF * n + d] - f_global[NDOF * n + d];
                }
                r
            })
            .collect();
        let displacements: Vec<[f64; NDOF]> = (0..self.nodes.len())
            .map(|n| {
                let mut d = [0.0; NDOF];
                for k in 0..NDOF {
                    d[k] = u_global[NDOF * n + k];
                }
                d
            })
            .collect();

        let mut stresses = Vec::with_capacity(self.elements.len());
        for elem in &self.elements {
            let coords = self.element_coords(elem);
            let dofs = self.element_dofs(elem);
            let u_e: Vec<f64> = dofs.iter().map(|&g| u_global[g]).collect();
            stresses.push(element_stress(elem, &coords, &u_e)?);
        }

        Ok(ShellAnalysisResult {
            displacements,
            reactions,
            stresses,
            total_load,
            solver_name,
        })
    }
}

// ---------------------------------------------------------------------------
// Public element-level API (for mixed assembly into a 3-D frame model)
// ---------------------------------------------------------------------------

/// Element stiffness in the **global** frame, row-major 24×24.
///
/// `coords` are the four node coordinates in element order (node 0 → 3);
/// DOF indexing is `6 * node + d` with `d` in `[ux, uy, uz, rx, ry, rz]` and
/// `node` the **local** (element-order) node, `0..=3`.  That is the same
/// global DOF order used by
/// [`FrameModel3D`](crate::FrameModel3D) (`6·node + dof`), so the returned
/// block scatters into a frame model with no reordering.
///
/// The matrix is `K_g = R · K_l · Rᵀ` with `R` the element frame built by the
/// same routine that [`ShellModel`] uses: its columns are `[ex, ey, ez]`,
/// with `x` along node 0 → 1, `z` normal to the element, `y = z × x`.
///
/// # Winding
///
/// Nodes must be ordered counter-clockwise **seen from the positive local
/// normal** (`+z`).  Reversing the order flips the normal, and therefore the
/// sign of the bending/shear coupling terms relative to the global axes.
///
/// # Errors
///
/// [`FemError::InvalidModel`] for degenerate geometry (coincident nodes 0/1,
/// zero area, or colinear nodes).
pub fn element_global_stiffness(
    elem: &ShellElement,
    coords: &[[f64; 3]; 4],
) -> Result<[f64; 576], FemError> {
    let (frame, proj) = local_frame(coords)?;
    let klocal = local_stiffness(elem, &proj)?;
    Ok(rotate_to_global(&klocal, &frame))
}

/// Membrane/bending fields recovered from a **global** element DOF vector.
///
/// `u_e_global` holds the 24 element DOFs in `6 * local_node + d` order with
/// `d` in `[ux, uy, uz, rx, ry, rz]`; the same order
/// [`element_global_stiffness`] uses, so `u_e_global` is the slice of a
/// [`FrameAnalysisResult3D`](crate::FrameAnalysisResult3D) displacement
/// vector gathered at a shell's nodes.  The nodal DOF are rotated into the
/// element frame before the membrane (plane stress) and bending (Mindlin
/// plate) fields are evaluated, exactly as [`ShellModel`] does internally.
///
/// Winding follows [`element_global_stiffness`]: counter-clockwise seen from
/// the positive local normal.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if `u_e_global` is not exactly 24 long;
/// [`FemError::InvalidModel`] for degenerate geometry.
pub fn element_stress_global(
    elem: &ShellElement,
    coords: &[[f64; 3]; 4],
    u_e_global: &[f64],
) -> Result<ShellElementStress, FemError> {
    if u_e_global.len() != 24 {
        return Err(FemError::InvalidInput(format!(
            "shell element DOF vector must have 24 components, got {}",
            u_e_global.len()
        )));
    }
    element_stress(elem, coords, u_e_global)
}

/// Validate a shell's geometry without forming its stiffness.
pub(crate) fn validate_geometry(coords: &[[f64; 3]; 4]) -> Result<(), FemError> {
    local_frame(coords).map(|_| ())
}

/// Consistent nodal load vector for a **uniform pressure** on a flat quad,
/// in the **global** frame: 24 components in `6 * local_node + d` order with
/// `d` in `[ux, uy, uz, rx, ry, rz]` — the same order
/// [`element_global_stiffness`] uses.
///
/// # Formula
///
/// ```text
/// f_e[6·i + k] = ∫ N_i(ξ, η) · q · n_k dA     k = 0,1,2
/// ```
///
/// with `N_i` the bilinear Q4 shape functions, `q` the pressure (N/m²,
/// positive along the element's **positive local normal**) and `n` that
/// normal as a unit vector in global coordinates.  The integral is evaluated
/// with **2×2 Gauss** on the flat reference surface: `∫ N_i dA ≈ Σ_gp N_i(ξ_gp,
/// η_gp) · det J(ξ_gp)`.  Rotational DOFs receive **exactly zero** — a pressure
/// on a flat element has no moment resultant per node.
///
/// Because the shape functions form a partition of unity, `Σ_i ∫N_i dA` is the
/// element area exactly, so the translational resultant is `q·A·n`.
///
/// # Normal
///
/// The normal is the element frame's `z` axis from the same routine that
/// builds the stiffness (`x` along node 0 → 1, `z` normal to the element,
/// `y = z × x`).  Nodes must be ordered counter-clockwise **seen from the
/// positive local normal**; reversing them flips the load direction.
///
/// # Scope
///
/// Pressure acts on the flat reference surface and is **not** a follower load:
/// the direction is fixed by the undeformed geometry (linear static analysis,
/// no geometry update).
///
/// # Errors
///
/// [`FemError::InvalidInput`] if `pressure` is not finite;
/// [`FemError::InvalidModel`] for degenerate geometry (coincident nodes 0/1,
/// zero area, colinear nodes, non-positive Jacobian).
pub fn element_pressure_load(coords: &[[f64; 3]; 4], pressure: f64) -> Result<[f64; 24], FemError> {
    if !pressure.is_finite() {
        return Err(FemError::InvalidInput(format!(
            "shell pressure must be finite, got {pressure}"
        )));
    }
    let (r, proj) = local_frame(coords)?;
    // Third column of the frame matrix: the unit normal in global coordinates.
    let normal = [r[0][2], r[1][2], r[2][2]];

    // ∫ N_i dA by 2×2 Gauss (both weights are 1 on [-1,1]²).
    let g = 1.0_f64 / 3.0_f64.sqrt();
    let mut integral = [0.0_f64; 4];
    for xi in [-g, g] {
        for eta in [-g, g] {
            let (n, _) = plane::quad4_shape(xi, eta);
            let det = quad4_det_j(&proj, xi, eta)?;
            for i in 0..4 {
                integral[i] += n[i] * det;
            }
        }
    }

    let mut f = [0.0_f64; 24];
    for i in 0..4 {
        for k in 0..3 {
            f[NDOF * i + k] = pressure * normal[k] * integral[i];
        }
    }
    Ok(f)
}

/// Consistent nodal loads for a uniform **body** load on a flat shell.
///
/// Unlike a pressure ([`element_pressure_load`], which acts along the element
/// normal), this load has an independent global `direction` — self weight is
/// the motivating case: a vertical wall has a horizontal normal but a vertical
/// weight, so reusing the pressure direction would load the wall sideways.
///
/// `direction` is expected to be a **unit** vector (the model's
/// [`add_shell_body_load`](crate::FrameModel3D::add_shell_body_load)
/// unit-normalises it); `magnitude` is in N/m² of the element's flat reference
/// area.  The consistent nodal load on the translational DOFs is
///
/// ```text
/// f_e[6·i + k] = magnitude · direction[k] · ∫ N_i dA
/// ```
///
/// with `∫ N_i dA` evaluated by the same 2×2 Gauss rule as the pressure load.
/// Rotational DOFs get zero.  On a rectangle the four integrals are each
/// `A/4`, so the resultant is `magnitude · A · direction` applied at the
/// centroid.
///
/// # Errors
///
/// [`FemError::InvalidInput`] if `magnitude` or a direction component is not
/// finite; [`FemError::InvalidModel`] for degenerate geometry (same rules as
/// [`element_pressure_load`]).
pub fn element_body_load(
    coords: &[[f64; 3]; 4],
    direction: [f64; 3],
    magnitude: f64,
) -> Result<[f64; 24], FemError> {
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

    let (_, proj) = local_frame(coords)?;

    // ∫ N_i dA by 2×2 Gauss (both weights are 1 on [-1,1]²).
    let g = 1.0_f64 / 3.0_f64.sqrt();
    let mut integral = [0.0_f64; 4];
    for xi in [-g, g] {
        for eta in [-g, g] {
            let (n, _) = plane::quad4_shape(xi, eta);
            let det = quad4_det_j(&proj, xi, eta)?;
            for i in 0..4 {
                integral[i] += n[i] * det;
            }
        }
    }

    let mut f = [0.0_f64; 24];
    for i in 0..4 {
        for k in 0..3 {
            let v = magnitude * direction[k] * integral[i];
            if !v.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "shell body load produced a non-finite component at node {i}, \
                     axis {k}: {v}"
                )));
            }
            f[NDOF * i + k] = v;
        }
    }
    Ok(f)
}

/// Determinant of the Q4 Jacobian at `(ξ, η)` for nodes projected into the
/// local plane.
fn quad4_det_j(proj: &[[f64; 2]; 4], xi: f64, eta: f64) -> Result<f64, FemError> {
    let (_, dn) = plane::quad4_shape(xi, eta);
    let mut j = [[0.0_f64; 2]; 2];
    for i in 0..4 {
        for r in 0..2 {
            j[r][0] += dn[i][r] * proj[i][0];
            j[r][1] += dn[i][r] * proj[i][1];
        }
    }
    let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    if !det.is_finite() || det <= 0.0 {
        return Err(FemError::InvalidModel(format!(
            "degenerate quadrilateral (non-positive Jacobian {det} at ξ={xi}, η={eta})"
        )));
    }
    Ok(det)
}

// ---------------------------------------------------------------------------
// Element formulation
// ---------------------------------------------------------------------------

/// Build the local frame (`R`, global rows × local columns for `x`, `y`, `z`)
/// and the nodes projected into the local plane `(ξ, η)`.
fn local_frame(coords: &[[f64; 3]; 4]) -> Result<([[f64; 3]; 3], [[f64; 2]; 4]), FemError> {
    let p0 = coords[0];
    let ex_raw = sub(coords[1], p0);
    let lx = norm(ex_raw);
    if lx <= 1e-12 {
        return Err(FemError::InvalidModel(
            "degenerate shell element (nodes 0 and 1 coincide)".to_string(),
        ));
    }
    let ex = scale(ex_raw, 1.0 / lx);
    let d2 = sub(coords[2], p0);
    let d3 = sub(coords[3], p0);
    let nrm = cross(d2, d3);
    let ln = norm(nrm);
    if ln <= 1e-12 {
        return Err(FemError::InvalidModel(
            "degenerate shell element (zero area)".to_string(),
        ));
    }
    let ez = scale(nrm, 1.0 / ln);
    let ey_raw = cross(ez, ex);
    let ly = norm(ey_raw);
    if ly <= 1e-12 {
        return Err(FemError::InvalidModel(
            "degenerate shell element (colinear nodes)".to_string(),
        ));
    }
    let ey = scale(ey_raw, 1.0 / ly);
    let ex = cross(ey, ez);

    // R[global][local]: columns are the local axes in global coordinates.
    let r = [
        [ex[0], ey[0], ez[0]],
        [ex[1], ey[1], ez[1]],
        [ex[2], ey[2], ez[2]],
    ];
    let mut proj = [[0.0; 2]; 4];
    for i in 0..4 {
        let d = sub(coords[i], p0);
        proj[i] = [dot(d, ex), dot(d, ey)];
    }
    Ok((r, proj))
}

/// Shoelace area of the projected quadrilateral.
fn quad_area(p: &[[f64; 2]; 4]) -> f64 {
    let mut a = 0.0;
    for i in 0..4 {
        let j = (i + 1) % 4;
        a += p[i][0] * p[j][1] - p[j][0] * p[i][1];
    }
    0.5 * a.abs()
}

/// Element stiffness in local DOF order `[ux,uy,uz,rx,ry,rz]` per node
/// (row-major 24×24).
fn local_stiffness(elem: &ShellElement, proj: &[[f64; 2]; 4]) -> Result<[f64; 576], FemError> {
    let (e, nu) = (elem.material.e, elem.material.nu);
    let mut k = [0.0; 24 * 24];
    let proj4 = [proj[0], proj[1], proj[2], proj[3]];

    // Membrane (plane stress): local `(u, v)` -> shell DOF 0, 1.
    let pm = PlaneElement::Quad4 {
        nodes: [0, 1, 2, 3],
        material: PlaneMaterial::new(e, nu)?,
        thickness: elem.thickness,
        kind: PlaneKind::Stress,
    };
    let (km, dim_m) = plane::element_stiffness(&pm, &proj4)?;
    for i in 0..4 {
        for a in 0..2 {
            for j in 0..4 {
                for b in 0..2 {
                    k[(NDOF * i + a) * 24 + (NDOF * j + b)] +=
                        km[(2 * i + a) * dim_m + (2 * j + b)];
                }
            }
        }
    }

    // Bending (Mindlin plate): local `(w, φx, φy)` -> shell `(uz, θy, -θx)`.
    //   φx = θy  (shell DOF 4),  φy = -θx (shell DOF 3).
    let pb = PlateElement {
        nodes: [0, 1, 2, 3],
        material: PlateMaterial::new(e, nu)?,
        thickness: elem.thickness,
        shear_correction: elem.shear_correction,
    };
    let (kb, dim_b) = plate::element_stiffness(&pb, &proj4)?;
    let plate_map = |pi: usize| -> (usize, f64) {
        let node = pi / 3;
        match pi % 3 {
            0 => (NDOF * node + 2, 1.0),  // w -> uz
            1 => (NDOF * node + 4, 1.0),  // φx -> θy
            _ => (NDOF * node + 3, -1.0), // φy -> -θx
        }
    };
    for pi in 0..12 {
        let (si, sign_i) = plate_map(pi);
        for pj in 0..12 {
            let (sj, sign_j) = plate_map(pj);
            k[si * 24 + sj] += sign_i * sign_j * kb[pi * dim_b + pj];
        }
    }

    // Drilling regularisation on `rz` (shell DOF 5).
    let g = e / (2.0 * (1.0 + nu));
    let k_drill = DRILL_FACTOR * g * elem.thickness * quad_area(proj);
    for i in 0..4 {
        k[(NDOF * i + 5) * 24 + (NDOF * i + 5)] += k_drill;
    }

    Ok(k)
}

/// Rotate a 24×24 local stiffness into the global frame:
/// `K_global = R · K_local · Rᵀ`, applied per 3×3 translational/rotational block.
fn rotate_to_global(klocal: &[f64; 576], r: &[[f64; 3]; 3]) -> [f64; 576] {
    // 8 triplets: node i, kind 0 = translation (DOF 0..2), kind 1 = rotation (DOF 3..5).
    let mut kg = [0.0; 576];
    for ti in 0..8 {
        let ni = ti / 2;
        let ki = (ti % 2) * 3;
        for tj in 0..8 {
            let nj = tj / 2;
            let kj = (tj % 2) * 3;
            for a in 0..3 {
                for b in 0..3 {
                    let mut s = 0.0;
                    for c in 0..3 {
                        for d in 0..3 {
                            s += r[a][c]
                                * klocal[(NDOF * ni + ki + c) * 24 + NDOF * nj + kj + d]
                                * r[b][d];
                        }
                    }
                    kg[(NDOF * ni + ki + a) * 24 + NDOF * nj + kj + b] += s;
                }
            }
        }
    }
    kg
}

/// Membrane/bending fields at the element's nodes (from global DOF vector).
fn element_stress(
    elem: &ShellElement,
    coords: &[[f64; 3]; 4],
    u_e_global: &[f64],
) -> Result<ShellElementStress, FemError> {
    let (r, proj) = local_frame(coords)?;
    // Transform nodal DOF to local: local = Rᵀ · global (per triplet).
    let mut u_local = [0.0; 24];
    for i in 0..4 {
        for kind in 0..2 {
            for a in 0..3 {
                let mut s = 0.0;
                for g in 0..3 {
                    s += r[g][a] * u_e_global[NDOF * i + kind * 3 + g];
                }
                u_local[NDOF * i + kind * 3 + a] = s;
            }
        }
    }

    let pm = PlaneElement::Quad4 {
        nodes: [0, 1, 2, 3],
        material: PlaneMaterial::new(elem.material.e, elem.material.nu)?,
        thickness: elem.thickness,
        kind: PlaneKind::Stress,
    };
    let mut mem_disp = [0.0; 8];
    for i in 0..4 {
        mem_disp[2 * i] = u_local[NDOF * i];
        mem_disp[2 * i + 1] = u_local[NDOF * i + 1];
    }
    let membrane = plane::element_stress(&pm, &proj, &mem_disp)?.nodes;

    let pb = PlateElement {
        nodes: [0, 1, 2, 3],
        material: PlateMaterial::new(elem.material.e, elem.material.nu)?,
        thickness: elem.thickness,
        shear_correction: elem.shear_correction,
    };
    let mut plate_disp = [0.0; 12];
    for i in 0..4 {
        plate_disp[3 * i] = u_local[NDOF * i + 2]; // w
        plate_disp[3 * i + 1] = u_local[NDOF * i + 4]; // φx = θy
        plate_disp[3 * i + 2] = -u_local[NDOF * i + 3]; // φy = -θx
    }
    let bending = plate::element_stress(&pb, &proj, &plate_disp)?.nodes;

    Ok(ShellElementStress { membrane, bending })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> ShellMaterial {
        ShellMaterial::new(200.0e9, 0.3).unwrap()
    }

    /// A regular `n × n` flat shell mesh in the global `xy`-plane over `[0,a]²`.
    fn flat_mesh(n: usize, a: f64, t: f64, material: ShellMaterial) -> ShellModel {
        let mut m = ShellModel::new();
        for j in 0..=n {
            for i in 0..=n {
                m.add_node(a * i as f64 / n as f64, a * j as f64 / n as f64, 0.0)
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

    #[test]
    fn element_stiffness_is_symmetric_in_global_frame() {
        let mut m = ShellModel::new();
        // A tilted element to exercise the rotation.
        let pts = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.5],
            [2.0, 1.0, 0.9],
            [0.0, 1.0, 0.4],
        ];
        for p in pts {
            m.add_node(p[0], p[1], p[2]).unwrap();
        }
        m.add_quad4([0, 1, 2, 3], steel(), 0.1).unwrap();
        let elem = m.elements()[0];
        let coords = m.element_coords(&elem);
        let (r, proj) = local_frame(&coords).unwrap();
        let kl = local_stiffness(&elem, &proj).unwrap();
        let kg = rotate_to_global(&kl, &r);
        for i in 0..24 {
            for j in 0..24 {
                let a = kg[i * 24 + j];
                let b = kg[j * 24 + i];
                assert!(
                    (a - b).abs() <= 1e-6 * a.abs().max(b.abs()).max(1.0),
                    "K[{i}][{j}]"
                );
            }
        }
    }

    #[test]
    fn rigid_translation_is_stress_free() {
        let mut m = ShellModel::new();
        let disp = [3.0e-4, -2.0e-4, 5.0e-4];
        for [x, y] in [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]] {
            let n = m.add_node(x, y, 0.0).unwrap();
            for d in 0..3 {
                m.prescribe(n, d, disp[d]).unwrap();
            }
            for d in 3..6 {
                m.prescribe(n, d, 0.0).unwrap();
            }
        }
        m.add_quad4([0, 1, 2, 3], steel(), 0.1).unwrap();
        let r = m.solve().unwrap();
        let s = &r.stresses[0];
        assert!(s.max_von_mises() < 1e-3, "von Mises {}", s.max_von_mises());
        assert!(s.max_abs_moment() < 1e-6, "moment {}", s.max_abs_moment());
    }

    /// In-plane uniform tension on an inclined patch: `σ = E·ε` (plane stress).
    #[test]
    fn inclined_membrane_uniform_tension() {
        let (e, nu) = (200.0e9, 0.3);
        // A unit square rotated 30° about x and translated in space.
        let ang = 30.0_f64.to_radians();
        let (c, s) = (ang.cos(), ang.sin());
        let base = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        // Local x-axis: (c, s, 0); local y-axis: (-s, c, 0) — a pure in-plane rotation.
        let rot = |p: [f64; 3]| {
            [
                1.5 + c * p[0] - s * p[1],
                -0.7 + s * p[0] + c * p[1],
                2.0 + 0.0 * p[2],
            ]
        };
        let mut m = ShellModel::new();
        for p in base {
            let q = rot(p);
            m.add_node(q[0], q[1], q[2]).unwrap();
        }
        m.add_quad4([0, 1, 2, 3], ShellMaterial::new(e, nu).unwrap(), 0.05)
            .unwrap();
        // A uniform strain state ε_xx = 1e-3 along the local x-axis is imposed
        // by prescribing the exact linear displacement field; the element must
        // recover the matching constitutive stress.
        let eps = 1.0e-3;
        let axis = [c, s, 0.0];
        for (i, p) in base.iter().enumerate() {
            // local x coordinate of node i is p[0] (base square is 0..1).
            let xl = p[0];
            for d in 0..3 {
                m.prescribe(i, d, eps * xl * axis[d]).unwrap();
            }
        }
        // Freeze rotation DOFs so the bending part is inactive.
        for i in 0..4 {
            m.prescribe(i, 3, 0.0).unwrap();
            m.prescribe(i, 4, 0.0).unwrap();
            m.prescribe(i, 5, 0.0).unwrap();
        }
        let r = m.solve().unwrap();
        let s = &r.stresses[0];
        let sigma = s.membrane[0].xx;
        let expected = e / (1.0 - nu * nu) * eps;
        let rel = (sigma - expected).abs() / expected;
        assert!(rel < 1e-6, "σxx {sigma} vs {expected} (rel {rel})");
    }

    /// A thin cantilever plate strip modelled with shells matches
    /// Euler–Bernoulli beam theory (`δ = P L³ / 3EI`, `I = b t³/12`).
    #[test]
    fn cantilever_strip_matches_beam_theory() {
        let (l, b, t) = (5.0, 1.0, 0.05);
        let e = 200.0e9;
        let (nx, ny) = (20, 2);
        let mut m = ShellModel::new();
        for i in 0..=nx {
            for j in 0..=ny {
                m.add_node(l * i as f64 / nx as f64, b * j as f64 / ny as f64, 0.0)
                    .unwrap();
            }
        }
        let idx = |i: usize, j: usize| i * (ny + 1) + j;
        for i in 0..nx {
            for j in 0..ny {
                m.add_quad4(
                    [idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)],
                    ShellMaterial::new(e, 0.3).unwrap(),
                    t,
                )
                .unwrap();
            }
        }
        for j in 0..=ny {
            m.fix(idx(0, j), [true; 6]).unwrap();
        }
        let p = 100.0;
        for j in 0..=ny {
            m.nodal_load(idx(nx, j), [0.0, 0.0, -p / (ny + 1) as f64, 0.0, 0.0, 0.0])
                .unwrap();
        }
        let r = m.solve().unwrap();
        let mut tip = 0.0;
        for j in 0..=ny {
            tip += r.displacement(idx(nx, j)).unwrap()[2];
        }
        tip /= (ny + 1) as f64;
        let inertia = b * t.powi(3) / 12.0;
        let delta = p * l.powi(3) / (3.0 * e * inertia);
        let rel = (tip.abs() - delta).abs() / delta;
        assert!(rel < 0.05, "tip {} vs beam {delta} (rel {rel})", tip.abs());
    }

    /// A clamped square plate modelled with shells reproduces the classical
    /// centre deflection `0.00126 q a⁴ / D`.
    #[test]
    fn clamped_plate_matches_classical_solution() {
        let (a, t, q) = (1.0, 0.01, 1000.0);
        let mat = steel();
        let n = 8;
        let mut m = flat_mesh(n, a, t, mat);
        for j in 0..=n {
            for i in 0..=n {
                if i == 0 || i == n || j == 0 || j == n {
                    m.fix(j * (n + 1) + i, [true; 6]).unwrap();
                }
            }
        }
        let per_node = q * (a / n as f64).powi(2) / 4.0;
        for elem in m.elements().to_vec() {
            for &node in &elem.nodes {
                m.nodal_load(node, [0.0, 0.0, per_node, 0.0, 0.0, 0.0])
                    .unwrap();
            }
        }
        let r = m.solve().unwrap();
        let center = (n / 2) * (n + 1) + (n / 2);
        let w = r.displacement(center).unwrap()[2];
        let d = mat.e * t.powi(3) / (12.0 * (1.0 - mat.nu * mat.nu));
        let expected = 0.00126 * q * a.powi(4) / d;
        let rel = (w.abs() - expected).abs() / expected;
        assert!(rel < 0.05, "centre {w} vs {expected} (rel {rel})");
        assert!(r.is_balanced(1e-6));
    }

    #[test]
    fn invalid_models_are_rejected() {
        let mut m = ShellModel::new();
        assert!(m.solve().is_err(), "empty model must fail");

        let mut m = ShellModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let c = m.add_node(1.0, 1.0, 0.0).unwrap();
        assert!(m.add_quad4([a, b, c, 99], steel(), 0.1).is_err());
        assert!(m.add_quad4([a, b, c, a], steel(), 0.1).is_err());
        assert!(m.add_quad4([a, b, c, 0], steel(), 0.0).is_err());
        assert!(
            m.add_quad4_with_shear([a, b, c, 0], steel(), 0.1, -1.0)
                .is_err()
        );

        // Degenerate (colinear) element.
        let mut m = ShellModel::new();
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ] {
            m.add_node(p[0], p[1], p[2]).unwrap();
        }
        assert!(m.add_quad4([0, 1, 2, 3], steel(), 0.1).is_ok());
        assert!(m.solve().is_err(), "degenerate element must fail to solve");

        assert!(ShellMaterial::new(0.0, 0.3).is_err());
        assert!(ShellMaterial::new(1.0, 0.5).is_err());
        assert!(ShellMaterial::new(f64::NAN, 0.3).is_err());
    }
}
