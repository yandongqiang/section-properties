//! Shell elements in [`FrameModel3D`]: storage, loads, assembly, recovery
//! (child module of `frame3d`: shares the model's private state).
//!
//! Shells use the same six global DOFs per node as frame members, so
//! supports, springs, node local axes and rigid links apply unchanged.
//! See [`crate::shell`] for the element formulation.

use super::{FrameModel3D, SparseMatrix};
use crate::beam_fem::FemError;
use crate::shell::{ShellElement3D, ShellGeometry, ShellLoad, ShellLoadDir, ShellResult};

impl FrameModel3D {
    /// Add a shell element; returns its index.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] for an out-of-range node,
    /// [`FemError::InvalidModel`] for degenerate / non-convex geometry
    /// (material and thickness are validated by the [`ShellElement3D`]
    /// constructors).
    pub fn add_shell(&mut self, shell: ShellElement3D) -> Result<usize, FemError> {
        for &n in shell.nodes() {
            self.check_node(n)?;
        }
        shell.geometry(&self.shell_coords(&shell))?;
        self.shells.push(shell);
        Ok(self.shells.len() - 1)
    }

    /// Number of shell elements.
    pub fn n_shells(&self) -> usize {
        self.shells.len()
    }

    /// Borrow shell `idx`, or `None` if out of range.
    pub fn shell(&self, idx: usize) -> Option<&ShellElement3D> {
        self.shells.get(idx)
    }

    /// All shell elements.
    pub fn shells(&self) -> &[ShellElement3D] {
        &self.shells
    }

    /// Shell loads.
    pub fn shell_loads(&self) -> &[ShellLoad] {
        &self.shell_loads
    }

    /// Node coordinates of a shell (in its node order).
    pub fn shell_coords(&self, shell: &ShellElement3D) -> Vec<[f64; 3]> {
        shell
            .nodes()
            .iter()
            .map(|&n| {
                let p = self.nodes[n].coords();
                [p.0, p.1, p.2]
            })
            .collect()
    }

    /// Geometry (local frame, area, warpage) of shell `idx`.
    ///
    /// # Errors
    ///
    /// Out-of-range index or invalid geometry.
    pub fn shell_geometry(&self, idx: usize) -> Result<ShellGeometry, FemError> {
        let s = self.check_shell(idx)?;
        s.geometry(&self.shell_coords(s))
    }

    fn check_shell(&self, idx: usize) -> Result<&ShellElement3D, FemError> {
        self.shells.get(idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "shell {idx} out of bounds ({} shells)",
                self.shells.len()
            ))
        })
    }

    /// Uniform surface load `p` (force / area) on shell `shell`.
    ///
    /// # Errors
    ///
    /// Out-of-range shell or non-finite `p`.
    pub fn add_shell_pressure(
        &mut self,
        shell: usize,
        p: f64,
        dir: ShellLoadDir,
    ) -> Result<(), FemError> {
        self.check_shell(shell)?;
        if !p.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "shell pressure must be finite, got {p}"
            )));
        }
        self.shell_loads.push(ShellLoad::Pressure { shell, p, dir });
        Ok(())
    }

    /// Self-weight `ρ·t·g` of every shell, `gravity` the acceleration vector
    /// in global axes (e.g. `[0, 0, -9.80665]`).  Calling it twice doubles
    /// the load.
    ///
    /// # Errors
    ///
    /// Non-finite gravity.
    pub fn add_shell_self_weight(&mut self, gravity: [f64; 3]) -> Result<(), FemError> {
        if gravity.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "gravity vector must be finite".into(),
            ));
        }
        self.shell_loads.push(ShellLoad::SelfWeight { gravity });
        Ok(())
    }

    /// Remove all shell loads.
    pub fn clear_shell_loads(&mut self) {
        self.shell_loads.clear();
    }

    /// Rotate a `6n × 6n` global element matrix into the node frames
    /// (`Q K Qᵀ`).
    pub(super) fn rotate_nodes_matrix(&self, nodes: &[usize], k: &mut [Vec<f64>]) {
        let rs: Vec<Option<[[f64; 3]; 3]>> = nodes.iter().map(|&n| self.node_axes(n)).collect();
        if rs.iter().all(Option::is_none) {
            return;
        }
        let nd = k.len();
        // rows: K ← Q K
        for (bi, r) in rs.iter().enumerate() {
            let Some(r) = r else { continue };
            for blk in 0..2 {
                let b = 6 * bi + 3 * blk;
                for col in 0..nd {
                    let v = [k[b][col], k[b + 1][col], k[b + 2][col]];
                    for a in 0..3 {
                        k[b + a][col] = r[a][0] * v[0] + r[a][1] * v[1] + r[a][2] * v[2];
                    }
                }
            }
        }
        // columns: K ← K Qᵀ
        for (bi, r) in rs.iter().enumerate() {
            let Some(r) = r else { continue };
            for blk in 0..2 {
                let b = 6 * bi + 3 * blk;
                for row in k.iter_mut() {
                    let v = [row[b], row[b + 1], row[b + 2]];
                    for a in 0..3 {
                        row[b + a] = r[a][0] * v[0] + r[a][1] * v[1] + r[a][2] * v[2];
                    }
                }
            }
        }
    }

    /// Rotate a `6n` global element vector into the node frames.
    pub(super) fn rotate_nodes_vec(&self, nodes: &[usize], f: &mut [f64]) {
        for (bi, &n) in nodes.iter().enumerate() {
            if let Some(r) = self.node_axes(n) {
                for blk in 0..2 {
                    let b = 6 * bi + 3 * blk;
                    let v = [f[b], f[b + 1], f[b + 2]];
                    for a in 0..3 {
                        f[b + a] = r[a][0] * v[0] + r[a][1] * v[1] + r[a][2] * v[2];
                    }
                }
            }
        }
    }

    pub(super) fn scatter_nodes(
        &self,
        k_global: &mut SparseMatrix,
        nodes: &[usize],
        k: &[Vec<f64>],
    ) {
        let map: Vec<usize> = nodes
            .iter()
            .flat_map(|&n| (0..6).map(move |d| n * 6 + d))
            .collect();
        for (a, row) in k.iter().enumerate() {
            for (c, &v) in row.iter().enumerate() {
                if v != 0.0 {
                    k_global.add(map[a], map[c], v);
                }
            }
        }
    }

    /// Validate the shells against the current nodes (solver boundary).
    pub(super) fn validate_shells(&self) -> Result<(), FemError> {
        for (i, s) in self.shells.iter().enumerate() {
            for &n in s.nodes() {
                if n >= self.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "shell {i}: node {n} out of bounds (max {})",
                        self.nodes.len().saturating_sub(1)
                    )));
                }
            }
            s.geometry(&self.shell_coords(s))
                .map_err(|e| FemError::InvalidModel(format!("shell {i}: {e}")))?;
        }
        for l in &self.shell_loads {
            if let ShellLoad::Pressure { shell, .. } = l {
                self.check_shell(*shell)?;
            }
        }
        Ok(())
    }

    /// Add every shell stiffness to `k_global` (node frames).
    pub(super) fn assemble_shells(
        &self,
        k_global: &mut SparseMatrix,
        max_diag: &mut f64,
    ) -> Result<(), FemError> {
        for s in &self.shells {
            let mut k = s.global_stiffness(&self.shell_coords(s))?;
            self.rotate_nodes_matrix(s.nodes(), &mut k);
            for (a, row) in k.iter().enumerate() {
                *max_diag = max_diag.max(row[a].abs());
            }
            self.scatter_nodes(k_global, s.nodes(), &k);
        }
        Ok(())
    }

    /// Add the shell loads to the node-frame load vector `f`.
    pub(super) fn add_shell_loads(&self, f: &mut [f64]) -> Result<(), FemError> {
        let mut add = |s: &ShellElement3D, mut fe: Vec<f64>| {
            self.rotate_nodes_vec(s.nodes(), &mut fe);
            for (bi, &n) in s.nodes().iter().enumerate() {
                for d in 0..6 {
                    f[n * 6 + d] += fe[6 * bi + d];
                }
            }
        };
        for l in &self.shell_loads {
            match *l {
                ShellLoad::Pressure { shell, p, dir } => {
                    let s = self.check_shell(shell)?;
                    add(s, s.pressure_loads(&self.shell_coords(s), p, dir)?);
                }
                ShellLoad::SelfWeight { gravity } => {
                    for s in &self.shells {
                        if s.density() > 0.0 {
                            add(s, s.self_weight_loads(&self.shell_coords(s), gravity)?);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Shell results of a **global-axis** displacement vector (6 per node,
    /// e.g. [`FrameAnalysisResult3D::displacements`](super::FrameAnalysisResult3D)).
    /// Results are linear in `u`, so this also gives exact shell results of
    /// linear load combinations (not of SRSS/CQC envelopes).
    ///
    /// # Errors
    ///
    /// Wrong vector length or invalid shell geometry.
    pub fn shell_results(&self, displacements: &[f64]) -> Result<Vec<ShellResult>, FemError> {
        if displacements.len() != self.n_dof() {
            return Err(FemError::InvalidInput(format!(
                "displacement vector has {} entries for {} DOFs",
                displacements.len(),
                self.n_dof()
            )));
        }
        self.shells
            .iter()
            .map(|s| {
                let u: Vec<f64> = s
                    .nodes()
                    .iter()
                    .flat_map(|&n| displacements[n * 6..n * 6 + 6].iter().copied())
                    .collect();
                s.recover(&self.shell_coords(s), &u)
            })
            .collect()
    }

    /// Add the shell masses (density-based) to `mm` (node frames), with the
    /// translational direction mask `directions`.
    pub(super) fn assemble_shell_mass(
        &self,
        mm: &mut SparseMatrix,
        consistent: bool,
        directions: [bool; 3],
    ) -> Result<(), FemError> {
        for s in &self.shells {
            if s.density() == 0.0 {
                continue;
            }
            let mut m = s.mass_matrix(&self.shell_coords(s), consistent)?;
            let nd = m.len();
            for (d, on) in directions.iter().enumerate() {
                if !on {
                    for bi in 0..nd / 6 {
                        let off = 6 * bi + d;
                        for c in 0..nd {
                            m[off][c] = 0.0;
                            m[c][off] = 0.0;
                        }
                    }
                }
            }
            self.rotate_nodes_matrix(s.nodes(), &mut m);
            self.scatter_nodes(mm, s.nodes(), &m);
        }
        Ok(())
    }
}
