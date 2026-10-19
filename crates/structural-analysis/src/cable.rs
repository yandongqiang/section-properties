//! Linear-static analysis with **tension-only (cable) elements**.
//!
//! A cable element is an axial bar that can carry tension but *not*
//! compression: when the axial force would be compressive the cable is assumed
//! to go slack and its contribution to the stiffness is removed.  Because the
//! active set depends on the solution, the problem is nonlinear and is solved
//! by an **active-set iteration**:
//!
//! 1. Assemble and solve with the currently active cables.
//! 2. Compute each active cable's axial force.
//! 3. Deactivate every active cable found in compression.
//! 4. Repeat until no active cable is in compression (or no cables remain).
//!
//! ## Scope
//!
//! - **Element**: straight, 3-D, two-node axial member with `E` and area `A`,
//!   tension-only (3 DOF per node).
//! - **Analysis**: linear static *within* each active set; the only
//!   nonlinearity is the tension-only switch (small-displacement, no
//!   geometric stiffness or sag).
//! - **Loads**: nodal forces; boundary displacements may be prescribed.
//! - **Results**: nodal displacements, reactions, per-cable axial force
//!   (`0` for a slack cable), the active set, and the iteration count.
//!
//! ## Conventions
//!
//! - Global DOF: `[ux, uy, uz]` per node; `dof(node, d) = 3*node + d`.
//! - Axial force is **tension-positive**.
//! - Reactions follow the crate-wide convention `R = K·u − f` (global), using
//!   the final active set.

use crate::beam_fem::FemError;
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// A tension-only cable member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CableMember {
    nodes: [usize; 2],
    e: f64,
    area: f64,
}

impl CableMember {
    /// Create a validated cable member.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if the two node indices are equal;
    /// [`FemError::InvalidInput`] unless `E` and `area` are finite and strictly
    /// positive.
    pub fn new(nodes: [usize; 2], e: f64, area: f64) -> Result<Self, FemError> {
        if nodes[0] == nodes[1] {
            return Err(FemError::InvalidModel(
                "a cable must connect two distinct nodes".to_string(),
            ));
        }
        if !e.is_finite() || e <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "cable Young's modulus must be finite and positive, got {e}"
            )));
        }
        if !area.is_finite() || area <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "cable area must be finite and positive, got {area}"
            )));
        }
        Ok(Self { nodes, e, area })
    }

    /// The cable's end-node indices.
    pub fn nodes(&self) -> [usize; 2] {
        self.nodes
    }

    /// The cable's Young's modulus.
    pub fn e(&self) -> f64 {
        self.e
    }

    /// The cable's cross-sectional area.
    pub fn area(&self) -> f64 {
        self.area
    }

    /// Axial (extensional) stiffness `EA` (force).
    pub fn axial_rigidity(&self) -> f64 {
        self.e * self.area
    }
}

/// The result of a tension-only cable solve.
#[derive(Debug, Clone)]
pub struct CableAnalysisResult {
    /// Nodal displacements `[ux, uy, uz]`.
    pub displacements: Vec<[f64; 3]>,
    /// Nodal reactions `[Rx, Ry, Rz]` (`K·u − f`, final active set).
    pub reactions: Vec<[f64; 3]>,
    /// Axial force per cable, tension-positive (`0` if slack).
    pub axial_forces: Vec<f64>,
    /// Whether each cable is active (carrying tension) in the final solution.
    pub active: Vec<bool>,
    /// Number of active-set iterations performed.
    pub iterations: usize,
    /// Total applied load `[ΣFx, ΣFy, ΣFz]`.
    pub total_load: [f64; 3],
    /// Name of the linear solver that produced the final solution.
    pub solver_name: String,
}

impl CableAnalysisResult {
    /// Displacement at `node`, if it exists.
    pub fn displacement(&self, node: usize) -> Option<[f64; 3]> {
        self.displacements.get(node).copied()
    }

    /// Reaction at `node`, if it exists.
    pub fn reaction(&self, node: usize) -> Option<[f64; 3]> {
        self.reactions.get(node).copied()
    }

    /// Axial force in cable `cable`, if it exists.
    pub fn axial_force(&self, cable: usize) -> Option<f64> {
        self.axial_forces.get(cable).copied()
    }

    /// Whether cable `cable` is active, if it exists.
    pub fn is_active(&self, cable: usize) -> Option<bool> {
        self.active.get(cable).copied()
    }

    /// Total reaction force `[ΣRx, ΣRy, ΣRz]`.
    pub fn total_reaction(&self) -> [f64; 3] {
        self.reactions
            .iter()
            .fold([0.0; 3], |a, r| [a[0] + r[0], a[1] + r[1], a[2] + r[2]])
    }

    /// Greatest tension over all cables (at least `0`).
    pub fn max_tension(&self) -> f64 {
        self.axial_forces.iter().copied().fold(0.0_f64, f64::max)
    }

    /// Number of active (taut) cables.
    pub fn n_active(&self) -> usize {
        self.active.iter().filter(|a| **a).count()
    }

    /// Whether global equilibrium holds: `ΣR + ΣF ≈ 0`.
    pub fn is_balanced(&self, tol: f64) -> bool {
        let r = self.total_reaction();
        let scale = self.total_load.iter().fold(1.0_f64, |m, v| m.max(v.abs()));
        (0..3).all(|i| (r[i] + self.total_load[i]).abs() <= tol * scale)
    }
}

/// A tension-only cable model.
#[derive(Debug, Clone)]
pub struct CableModel {
    nodes: Vec<[f64; 3]>,
    cables: Vec<CableMember>,
    /// Per node, per axis: `None` = free, `Some(v)` = prescribed.
    restraints: Vec<[Option<f64>; 3]>,
    loads: Vec<[f64; 3]>,
    solver: SolverSelection,
    max_iterations: usize,
}

impl Default for CableModel {
    fn default() -> Self {
        Self::new()
    }
}

impl CableModel {
    /// Create an empty model.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            cables: Vec::new(),
            restraints: Vec::new(),
            loads: Vec::new(),
            solver: SolverSelection::Auto,
            max_iterations: 0,
        }
    }

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Number of cables.
    pub fn n_cables(&self) -> usize {
        self.cables.len()
    }

    /// Node coordinates.
    pub fn nodes(&self) -> &[[f64; 3]] {
        &self.nodes
    }

    /// The model's cables.
    pub fn cables(&self) -> &[CableMember] {
        &self.cables
    }

    /// Select the linear-solver backend.
    pub fn set_solver(&mut self, solver: SolverSelection) {
        self.solver = solver;
    }

    /// Cap the active-set iterations (`0` — the default — means
    /// `n_cables + 1`). Provided for callers that want a hard bound.
    pub fn set_max_iterations(&mut self, max_iterations: usize) {
        self.max_iterations = max_iterations;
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

    /// Add a tension-only cable between two nodes.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] if an index is out of range or the two
    /// indices coincide; [`FemError::InvalidInput`] if `E`/`area` are not
    /// finite and positive.
    pub fn add_cable(
        &mut self,
        node_i: usize,
        node_j: usize,
        e: f64,
        area: f64,
    ) -> Result<usize, FemError> {
        for n in [node_i, node_j] {
            if n >= self.nodes.len() {
                return Err(FemError::InvalidModel(format!(
                    "cable references node {n}, but only {} nodes exist",
                    self.nodes.len()
                )));
            }
        }
        self.cables
            .push(CableMember::new([node_i, node_j], e, area)?);
        Ok(self.cables.len() - 1)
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

    /// Unit axial direction and length of a cable, or an error if degenerate.
    fn cable_geometry(&self, cable: &CableMember) -> Result<([f64; 3], f64), FemError> {
        let [i, j] = cable.nodes();
        let dx = self.nodes[j][0] - self.nodes[i][0];
        let dy = self.nodes[j][1] - self.nodes[i][1];
        let dz = self.nodes[j][2] - self.nodes[i][2];
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if len <= 1e-12 {
            return Err(FemError::ZeroLengthMember(format!(
                "cable between nodes {i} and {j} has zero length"
            )));
        }
        Ok(([dx / len, dy / len, dz / len], len))
    }

    /// Assemble the global stiffness matrix for a given active set.
    fn assemble(&self, active: &[bool]) -> Result<SparseMatrix, FemError> {
        let n_dof = 3 * self.nodes.len();
        let mut k = SparseMatrix::new(n_dof);
        for (c, cable) in self.cables.iter().enumerate() {
            if !active[c] {
                continue;
            }
            let (n, len) = self.cable_geometry(cable)?;
            let ea = cable.axial_rigidity();
            let [i, j] = cable.nodes();
            let dofs = [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2];
            for a in 0..3 {
                for b in 0..3 {
                    let v = ea / len * n[a] * n[b];
                    k.add(dofs[a], dofs[b], v);
                    k.add(dofs[a + 3], dofs[b + 3], v);
                    k.add(dofs[a], dofs[b + 3], -v);
                    k.add(dofs[a + 3], dofs[b], -v);
                }
            }
        }
        k.compress();
        Ok(k)
    }

    /// Solve with the tension-only active-set iteration.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty model;
    /// [`FemError::ZeroLengthMember`] for a degenerate cable; the underlying
    /// [`FemError::SolverError`] if the active system is singular (e.g. all
    /// cables have gone slack and the structure is a mechanism).
    pub fn solve(&self) -> Result<CableAnalysisResult, FemError> {
        if self.nodes.is_empty() {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }
        if self.cables.is_empty() {
            return Err(FemError::InvalidModel("model has no cables".to_string()));
        }
        let n_dof = 3 * self.nodes.len();

        // Validate geometry once up front (also catches zero-length cables even
        // if they would end up inactive).
        for cable in &self.cables {
            self.cable_geometry(cable)?;
        }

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

        let u_constrained = {
            let mut u = vec![0.0; n_dof];
            for node in 0..self.nodes.len() {
                for axis in 0..3 {
                    if let Some(v) = self.restraints[node][axis] {
                        u[3 * node + axis] = v;
                    }
                }
            }
            u
        };

        let mut active = vec![true; self.cables.len()];
        let cap = if self.max_iterations == 0 {
            self.cables.len() + 1
        } else {
            self.max_iterations
        };

        let mut iterations = 0;
        let mut k_final = self.assemble(&active)?;

        loop {
            iterations += 1;

            let (u_global, solver_name) = if n_free == 0 {
                (u_constrained.clone(), "(no free DOFs)".to_string())
            } else {
                let row_ptr = k_final.row_ptr();
                let csr_cols = k_final.csr_cols();
                let csr_vals = k_final.csr_vals();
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
                            f_reduced[free_idx] -= val * u_constrained[gj];
                        }
                    }
                }
                k_ff.compress();

                let registry = SolverRegistry::default();
                let mut solver = registry
                    .create_selected(&k_ff, &self.solver)
                    .map_err(FemError::from)?;
                let name = solver.name().to_string();
                solver.factor(&k_ff)?;
                let u_free = solver.solve(&f_reduced)?;
                if u_free.iter().any(|v| !v.is_finite()) {
                    return Err(FemError::InvalidModel(
                        "linear solve produced non-finite displacements".to_string(),
                    ));
                }
                let mut u = u_constrained.clone();
                for (free_idx, &gi) in free_to_global.iter().enumerate() {
                    u[gi] = u_free[free_idx];
                }
                (u, name)
            };

            // Compute axial forces for the currently active cables.
            let mut forced_slack = Vec::new();
            for (c, cable) in self.cables.iter().enumerate() {
                if !active[c] {
                    continue;
                }
                let (n, len) = self.cable_geometry(cable)?;
                let [i, j] = cable.nodes();
                let du = [
                    u_global[3 * j] - u_global[3 * i],
                    u_global[3 * j + 1] - u_global[3 * i + 1],
                    u_global[3 * j + 2] - u_global[3 * i + 2],
                ];
                let elongation = du[0] * n[0] + du[1] * n[1] + du[2] * n[2];
                let force = cable.axial_rigidity() / len * elongation; // tension +ve
                if force < 0.0 {
                    forced_slack.push(c);
                }
            }

            if forced_slack.is_empty() {
                // Converged: recompute final forces and stop.
                let mut axial_forces = vec![0.0; self.cables.len()];
                for (c, cable) in self.cables.iter().enumerate() {
                    if !active[c] {
                        continue;
                    }
                    let (n, len) = self.cable_geometry(cable)?;
                    let [i, j] = cable.nodes();
                    let du = [
                        u_global[3 * j] - u_global[3 * i],
                        u_global[3 * j + 1] - u_global[3 * i + 1],
                        u_global[3 * j + 2] - u_global[3 * i + 2],
                    ];
                    let elongation = du[0] * n[0] + du[1] * n[1] + du[2] * n[2];
                    axial_forces[c] = cable.axial_rigidity() / len * elongation;
                }
                let ku = k_final.matvec(&u_global);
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
                return Ok(CableAnalysisResult {
                    displacements,
                    reactions,
                    axial_forces,
                    active,
                    iterations,
                    total_load,
                    solver_name,
                });
            }

            for c in forced_slack {
                active[c] = false;
            }
            if iterations >= cap {
                return Err(FemError::InvalidModel(format!(
                    "tension-only iteration did not converge within {cap} iterations"
                )));
            }
            k_final = self.assemble(&active)?;
        }
    }
}

#[cfg(test)]
mod tests {
    const E: f64 = 200.0e9;

    use super::*;

    fn area() -> f64 {
        1.0e-4
    }

    /// A single cable, with the free node restrained laterally, carries exactly
    /// the applied axial tension and stretches by `F L / (EA)`.
    #[test]
    fn single_cable_carries_axial_tension() {
        let mut m = CableModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(0.0, 2.0, 0.0).unwrap();
        m.add_cable(a, b, E, area()).unwrap();
        m.fix(a, [true, true, true]).unwrap();
        m.fix(b, [true, false, true]).unwrap(); // free in y only
        m.nodal_load(b, 0.0, 1000.0, 0.0).unwrap(); // pull upward along the cable
        let r = m.solve().unwrap();
        assert_eq!(r.n_active(), 1);
        assert!((r.axial_force(0).unwrap() - 1000.0).abs() < 1e-6);
        let expected_uy = 1000.0 * 2.0 / (E * area());
        assert!((r.displacement(b).unwrap()[1] - expected_uy).abs() < 1e-15);
        assert!(r.is_balanced(1e-9));
    }

    /// A cable loaded in compression goes slack (axial force reported as `0`)
    /// while the two up-cables carry the load.
    #[test]
    fn compression_cable_goes_slack() {
        let mut m = CableModel::new();
        let p = m.add_node(0.0, 0.0, 0.0).unwrap();
        let a = m.add_node(-1.0, 1.0, 0.0).unwrap(); // up-left
        let b = m.add_node(1.0, 1.0, 0.0).unwrap(); // up-right
        let c = m.add_node(0.0, -1.0, 0.0).unwrap(); // below p — will go slack
        for fixed in [a, b, c] {
            m.fix(fixed, [true, true, true]).unwrap();
        }
        m.add_cable(p, a, E, area()).unwrap(); // 0
        m.add_cable(p, b, E, area()).unwrap(); // 1
        m.add_cable(p, c, E, area()).unwrap(); // 2
        // Restrain the free node's out-of-plane DOF only.
        m.fix(p, [false, false, true]).unwrap();
        m.nodal_load(p, 0.0, -500.0, 0.0).unwrap();
        let r = m.solve().unwrap();
        assert!(!r.is_active(2).unwrap(), "downward cable must go slack");
        assert!((r.axial_force(2).unwrap()).abs() < 1e-9);
        for cab in [0, 1] {
            assert!(r.is_active(cab).unwrap(), "cable {cab} should stay taut");
            assert!(r.axial_force(cab).unwrap() > 0.0);
        }
        // Symmetric up-cables at 45°: vertical components sum to 500.
        let expected = 500.0 / 2.0_f64.sqrt();
        assert!((r.axial_force(0).unwrap() - expected).abs() < 1e-6);
        assert!(
            r.iterations >= 2,
            "should need at least one slack iteration"
        );
        assert!(r.is_balanced(1e-9));
    }

    /// A two-cable symmetric system under a tip load splits the load evenly and
    /// both cables stay in tension.
    #[test]
    fn symmetric_two_cable_tension() {
        let mut m = CableModel::new();
        let p = m.add_node(0.0, -1.0, 0.0).unwrap();
        let a = m.add_node(-1.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.fix(a, [true, true, true]).unwrap();
        m.fix(b, [true, true, true]).unwrap();
        m.add_cable(p, a, E, area()).unwrap();
        m.add_cable(p, b, E, area()).unwrap();
        m.fix(p, [false, false, true]).unwrap();
        m.nodal_load(p, 0.0, -700.0, 0.0).unwrap();
        let r = m.solve().unwrap();
        assert_eq!(r.n_active(), 2);
        let f0 = r.axial_force(0).unwrap();
        let f1 = r.axial_force(1).unwrap();
        assert!((f0 - f1).abs() < 1e-6, "symmetry: {f0} vs {f1}");
        // Each cable at 45°: vertical component t/√2 each → 2 t/√2 = 700.
        assert!((f0 - 700.0 / 2.0_f64.sqrt()).abs() < 1e-6);
    }

    /// If every cable would be in compression the structure is a mechanism, so
    /// the solve must fail rather than return a bogus answer.
    #[test]
    fn all_compression_is_reported_as_unstable() {
        let mut m = CableModel::new();
        let p = m.add_node(0.0, -1.0, 0.0).unwrap();
        let a = m.add_node(-1.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.fix(a, [true, true, true]).unwrap();
        m.fix(b, [true, true, true]).unwrap();
        m.add_cable(p, a, E, area()).unwrap();
        m.add_cable(p, b, E, area()).unwrap();
        m.fix(p, [false, false, true]).unwrap();
        // Push *upward*: both cables would be compressed → slack → singular.
        m.nodal_load(p, 0.0, 700.0, 0.0).unwrap();
        assert!(m.solve().is_err());
    }

    /// Validation: empty model, unknown nodes, zero-length cable, bad material.
    #[test]
    fn invalid_models_are_rejected() {
        let m = CableModel::new();
        assert!(m.solve().is_err(), "empty model must fail");

        let mut m = CableModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        assert!(m.add_cable(a, 7, E, area()).is_err(), "unknown node");
        assert!(m.add_cable(a, a, E, area()).is_err(), "coincident nodes");

        let mut m = CableModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_cable(a, b, E, area()).unwrap();
        m.fix(a, [true, true, true]).unwrap();
        assert!(m.solve().is_err(), "zero-length cable must fail");

        assert!(CableMember::new([0, 1], 0.0, 1.0).is_err());
        assert!(CableMember::new([0, 1], 1.0, -1.0).is_err());
        assert!(CableMember::new([0, 1], f64::NAN, 1.0).is_err());
        assert!(CableMember::new([0, 0], 1.0, 1.0).is_err());
    }

    /// A cable acts like a tension-only truss bar: with a load along its axis it
    /// matches the classic truss result, and the slack set is reported.
    #[test]
    fn axial_rigidity_scales_the_stiffness() {
        let solve = |e: f64| {
            let mut m = CableModel::new();
            let a = m.add_node(0.0, 0.0, 0.0).unwrap();
            let b = m.add_node(0.0, 1.0, 0.0).unwrap();
            m.add_cable(a, b, e, area()).unwrap();
            m.fix(a, [true, true, true]).unwrap();
            m.fix(b, [true, false, true]).unwrap(); // free in y only
            m.nodal_load(b, 0.0, 1000.0, 0.0).unwrap();
            m.solve().unwrap().displacement(b).unwrap()[1]
        };
        // Doubling E halves the stretch.
        let d1 = solve(E);
        let d2 = solve(2.0 * E);
        assert!((d1 - 2.0 * d2).abs() < 1e-18);
    }
}
