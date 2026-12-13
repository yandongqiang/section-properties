//! Solid elements in [`FrameModel3D`]: storage, loads, assembly, recovery
//! (child module of `frame3d`: shares the model's private state).
//!
//! Solids use the translational part of the same six global DOFs per node
//! as frame members and shells, so supports, springs, node local axes and
//! rigid links apply unchanged.  Rotational DOFs carry no solid stiffness;
//! `assemble_solids` adds a small penalty
//! diagonal ([`ROTATIONAL_PENALTY_FACTOR`](crate::solid::ROTATIONAL_PENALTY_FACTOR)
//! `· E · V` of the largest adjacent solid) at nodes touched **only** by
//! solids, so solid-only models solve.  The penalty is uncoupled from the
//! translations: with no applied nodal moment the rotations stay zero and
//! translational results are unaffected; an applied moment at a solid-only
//! node is resisted only by this penalty (nearly free rotation).
//! See [`crate::solid`] for the element formulation.

use super::{FrameModel3D, Link3D, SparseMatrix};
use crate::beam_fem::FemError;
use crate::solid::{SolidElement3D, SolidLoad, SolidResult};

impl FrameModel3D {
    /// Add a solid element; returns its index.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] for an out-of-range node,
    /// [`FemError::InvalidModel`] for degenerate / inverted geometry
    /// (material is validated by the [`SolidElement3D`] constructors).
    pub fn add_solid(&mut self, solid: SolidElement3D) -> Result<usize, FemError> {
        for &n in solid.nodes() {
            self.check_node(n)?;
        }
        solid.validate_geometry(&self.solid_coords(&solid))?;
        self.solids.push(solid);
        Ok(self.solids.len() - 1)
    }

    /// Number of solid elements.
    pub fn n_solids(&self) -> usize {
        self.solids.len()
    }

    /// Borrow solid `idx`, or `None` if out of range.
    pub fn solid(&self, idx: usize) -> Option<&SolidElement3D> {
        self.solids.get(idx)
    }

    /// All solid elements.
    pub fn solids(&self) -> &[SolidElement3D] {
        &self.solids
    }

    /// Solid loads.
    pub fn solid_loads(&self) -> &[SolidLoad] {
        &self.solid_loads
    }

    /// Remove all solid elements and solid loads.
    pub fn clear_solids(&mut self) {
        self.solids.clear();
        self.solid_loads.clear();
    }

    /// Node coordinates of a solid (in its node order).
    pub fn solid_coords(&self, solid: &SolidElement3D) -> Vec<[f64; 3]> {
        solid
            .nodes()
            .iter()
            .map(|&n| {
                let p = self.nodes[n].coords();
                [p.0, p.1, p.2]
            })
            .collect()
    }

    fn check_solid(&self, idx: usize) -> Result<&SolidElement3D, FemError> {
        self.solids.get(idx).ok_or_else(|| {
            FemError::InvalidInput(format!(
                "solid {idx} out of bounds ({} solids)",
                self.solids.len()
            ))
        })
    }

    /// Uniform pressure `p` (force / area, **positive inward**) on face
    /// `face` of solid `solid` (face numbering: see
    /// [`SolidKind::faces`](crate::solid::SolidKind::faces)).
    ///
    /// # Errors
    ///
    /// Out-of-range solid or face, or non-finite `p`.
    pub fn add_solid_face_pressure(
        &mut self,
        solid: usize,
        face: usize,
        p: f64,
    ) -> Result<(), FemError> {
        self.check_solid(solid)?.face_nodes(face)?;
        if !p.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "solid face pressure must be finite, got {p}"
            )));
        }
        self.solid_loads
            .push(SolidLoad::FacePressure { solid, face, p });
        Ok(())
    }

    /// Self-weight `ρ·g` of every solid, `gravity` the acceleration vector
    /// in global axes (e.g. `[0, 0, -9.80665]`).  Calling it twice doubles
    /// the load.
    ///
    /// # Errors
    ///
    /// Non-finite gravity.
    pub fn add_solid_self_weight(&mut self, gravity: [f64; 3]) -> Result<(), FemError> {
        if gravity.iter().any(|v| !v.is_finite()) {
            return Err(FemError::InvalidInput(
                "gravity vector must be finite".into(),
            ));
        }
        self.solid_loads.push(SolidLoad::SelfWeight { gravity });
        Ok(())
    }

    /// Remove all solid loads.
    pub fn clear_solid_loads(&mut self) {
        self.solid_loads.clear();
    }

    /// Validate the solids against the current nodes (solver boundary).
    pub(super) fn validate_solids(&self) -> Result<(), FemError> {
        for (i, s) in self.solids.iter().enumerate() {
            for &n in s.nodes() {
                if n >= self.nodes.len() {
                    return Err(FemError::InvalidModel(format!(
                        "solid {i}: node {n} out of bounds (max {})",
                        self.nodes.len().saturating_sub(1)
                    )));
                }
            }
            s.validate_geometry(&self.solid_coords(s))
                .map_err(|e| FemError::InvalidModel(format!("solid {i}: {e}")))?;
        }
        for l in &self.solid_loads {
            if let SolidLoad::FacePressure { solid, face, .. } = l {
                self.check_solid(*solid)?.face_nodes(*face)?;
            }
        }
        Ok(())
    }

    /// Add every solid stiffness to `k_global` (node frames), plus the
    /// rotational penalty diagonal at solid-only nodes (see module docs).
    pub(super) fn assemble_solids(
        &self,
        k_global: &mut SparseMatrix,
        max_diag: &mut f64,
    ) -> Result<(), FemError> {
        if self.solids.is_empty() {
            return Ok(());
        }
        // Nodes that also carry rotational stiffness / coupling from
        // members, shells, springs or links need no penalty.
        let mut coupled = vec![false; self.nodes.len()];
        for m in &self.members {
            coupled[m.node_i] = true;
            coupled[m.node_j] = true;
        }
        for s in &self.shells {
            for &n in s.nodes() {
                coupled[n] = true;
            }
        }
        for sp in &self.springs {
            coupled[sp.node] = true;
        }
        for l in &self.links {
            match *l {
                Link3D::Elastic { node_i, node_j, .. } => {
                    coupled[node_i] = true;
                    coupled[node_j] = true;
                }
                Link3D::Rigid { master, slave, .. } => {
                    coupled[master] = true;
                    coupled[slave] = true;
                }
            }
        }
        let mut penalty = vec![0.0f64; self.nodes.len()];
        for s in &self.solids {
            let coords = self.solid_coords(s);
            let mut k = s.global_stiffness(&coords)?;
            self.rotate_nodes_matrix(s.nodes(), &mut k);
            for (a, row) in k.iter().enumerate() {
                *max_diag = max_diag.max(row[a].abs());
            }
            self.scatter_nodes(k_global, s.nodes(), &k);
            let p = s.rotational_penalty(&coords)?;
            for &n in s.nodes() {
                penalty[n] = penalty[n].max(p);
            }
        }
        for (n, &p) in penalty.iter().enumerate() {
            if p > 0.0 && !coupled[n] {
                for d in 3..6 {
                    k_global.add(n * 6 + d, n * 6 + d, p);
                }
            }
        }
        Ok(())
    }

    /// Add the solid loads to the node-frame load vector `f`.
    pub(super) fn add_solid_loads(&self, f: &mut [f64]) -> Result<(), FemError> {
        let mut add = |s: &SolidElement3D, mut fe: Vec<f64>| {
            self.rotate_nodes_vec(s.nodes(), &mut fe);
            for (bi, &n) in s.nodes().iter().enumerate() {
                for d in 0..6 {
                    f[n * 6 + d] += fe[6 * bi + d];
                }
            }
        };
        for l in &self.solid_loads {
            match *l {
                SolidLoad::FacePressure { solid, face, p } => {
                    let s = self.check_solid(solid)?;
                    add(s, s.face_pressure_loads(&self.solid_coords(s), face, p)?);
                }
                SolidLoad::SelfWeight { gravity } => {
                    for s in &self.solids {
                        if s.density() > 0.0 {
                            add(s, s.self_weight_loads(&self.solid_coords(s), gravity)?);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Solid results of a **global-axis** displacement vector (6 per node,
    /// e.g. [`FrameAnalysisResult3D::displacements`](super::FrameAnalysisResult3D)).
    /// Results are linear in `u`, so this also gives exact solid results of
    /// linear load combinations (not of SRSS/CQC envelopes).
    ///
    /// # Errors
    ///
    /// Wrong vector length or invalid solid geometry.
    pub fn solid_results(&self, displacements: &[f64]) -> Result<Vec<SolidResult>, FemError> {
        if displacements.len() != self.n_dof() {
            return Err(FemError::InvalidInput(format!(
                "displacement vector has {} entries for {} DOFs",
                displacements.len(),
                self.n_dof()
            )));
        }
        self.solids
            .iter()
            .map(|s| {
                let u: Vec<f64> = s
                    .nodes()
                    .iter()
                    .flat_map(|&n| displacements[n * 6..n * 6 + 6].iter().copied())
                    .collect();
                s.recover(&self.solid_coords(s), &u)
            })
            .collect()
    }

    /// Add the solid masses (density-based, translational only) to `mm`
    /// (node frames), with the translational direction mask `directions`.
    ///
    /// Hook for the dynamics mass assembly (`frame3d_dynamics::mass_matrix`,
    /// next to `assemble_shell_mass`); not yet called from there.
    #[allow(dead_code)]
    pub(super) fn assemble_solid_mass(
        &self,
        mm: &mut SparseMatrix,
        consistent: bool,
        directions: [bool; 3],
    ) -> Result<(), FemError> {
        for s in &self.solids {
            if s.density() == 0.0 {
                continue;
            }
            let mut m = s.mass_matrix(&self.solid_coords(s), consistent)?;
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

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameAnalysisResult3D, FrameSolver3D};
    use crate::solid::SolidIntegration;

    const E: f64 = 2.0e11;
    const NU: f64 = 0.3;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol * (1.0 + b.abs())
    }

    /// Hex8 block mesh `[0,lx]×[0,ly]×[0,lz]`, `nx×ny×nz` elements.
    /// Returns the model, node index function values via `node(i,j,k)`
    /// closure equivalent (grid dims), and element indices in
    /// `(i,j,k)` lexicographic order.
    struct Block {
        model: FrameModel3D,
        nx: usize,
        ny: usize,
        nz: usize,
        elems: Vec<usize>,
    }

    impl Block {
        fn node(&self, i: usize, j: usize, k: usize) -> usize {
            (k * (self.ny + 1) + j) * (self.nx + 1) + i
        }
        fn elem(&self, i: usize, j: usize, k: usize) -> usize {
            self.elems[(k * self.ny + j) * self.nx + i]
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn hex_block(
        lx: f64,
        ly: f64,
        lz: f64,
        nx: usize,
        ny: usize,
        nz: usize,
        density: f64,
        integration: SolidIntegration,
    ) -> Block {
        let mut model = FrameModel3D::new();
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    model
                        .add_node(
                            lx * i as f64 / nx as f64,
                            ly * j as f64 / ny as f64,
                            lz * k as f64 / nz as f64,
                        )
                        .unwrap();
                }
            }
        }
        let node = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
        let mut elems = Vec::new();
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let nodes = [
                        node(i, j, k),
                        node(i + 1, j, k),
                        node(i + 1, j + 1, k),
                        node(i, j + 1, k),
                        node(i, j, k + 1),
                        node(i + 1, j, k + 1),
                        node(i + 1, j + 1, k + 1),
                        node(i, j + 1, k + 1),
                    ];
                    let el = SolidElement3D::hex8(nodes, E, NU, density)
                        .unwrap()
                        .with_integration(integration);
                    elems.push(model.add_solid(el).unwrap());
                }
            }
        }
        Block {
            model,
            nx,
            ny,
            nz,
            elems,
        }
    }

    fn solve(model: &FrameModel3D) -> FrameAnalysisResult3D {
        FrameSolver3D::from_model(model).unwrap().solve().unwrap()
    }

    #[test]
    fn uniaxial_tension_block() {
        // Symmetry BCs + tensile face pressure on +x: exact uniaxial state.
        let (lx, sigma) = (2.0, 1.0e8);
        let mut b = hex_block(lx, 1.0, 1.0, 2, 1, 1, 0.0, SolidIntegration::Full);
        for k in 0..=b.nz {
            for j in 0..=b.ny {
                b.model.fix_dof(b.node(0, j, k), Dof3D::Ux, 0.0).unwrap();
            }
        }
        for k in 0..=b.nz {
            for i in 0..=b.nx {
                b.model.fix_dof(b.node(i, 0, k), Dof3D::Uy, 0.0).unwrap();
            }
        }
        for j in 0..=b.ny {
            for i in 0..=b.nx {
                b.model.fix_dof(b.node(i, j, 0), Dof3D::Uz, 0.0).unwrap();
            }
        }
        // Face 3 is ξ=+1 (+x); negative pressure = outward tension.
        for j in 0..b.ny {
            for k in 0..b.nz {
                let e = b.elem(b.nx - 1, j, k);
                b.model.add_solid_face_pressure(e, 3, -sigma).unwrap();
            }
        }
        let res = solve(&b.model);
        assert_eq!(res.solid_results.len(), 2);
        for sr in &res.solid_results {
            let s = sr.at_centroid.stress;
            assert!(close(s[0], sigma, 1e-9), "σxx {s:?}");
            assert!(s[1..].iter().all(|&v| v.abs() < 1e-9 * sigma), "{s:?}");
            assert!(close(sr.at_centroid.von_mises, sigma, 1e-9));
            assert!(close(sr.at_centroid.principal[0], sigma, 1e-9));
        }
        // Elongation Δ = σL/E at the tip face.
        let tip = b.node(b.nx, 0, 0);
        let ux = res.displacement(tip, Dof3D::Ux).unwrap();
        assert!(close(ux, sigma * lx / E, 1e-9), "ux {ux:e}");
        // Poisson contraction at the top face.
        let top = b.node(b.nx, 0, b.nz);
        let uz = res.displacement(top, Dof3D::Uz).unwrap();
        assert!(close(uz, 1.0 - NU * sigma / E, 1e-9) || close(uz, -NU * sigma / E, 1e-9));
    }

    #[test]
    fn hydrostatic_compression_cube() {
        let p = 5.0e7;
        let mut b = hex_block(1.0, 1.0, 1.0, 1, 1, 1, 0.0, SolidIntegration::Full);
        // Minimal rigid-body restraint.
        let n0 = b.node(0, 0, 0);
        let n1 = b.node(1, 0, 0);
        let n3 = b.node(0, 1, 0);
        for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
            b.model.fix_dof(n0, d, 0.0).unwrap();
        }
        for d in [Dof3D::Uy, Dof3D::Uz] {
            b.model.fix_dof(n1, d, 0.0).unwrap();
        }
        b.model.fix_dof(n3, Dof3D::Uz, 0.0).unwrap();
        for face in 0..6 {
            b.model.add_solid_face_pressure(0, face, p).unwrap();
        }
        let res = solve(&b.model);
        let sr = &res.solid_results[0];
        for pt in std::iter::once(&sr.at_centroid).chain(sr.at_nodes.iter()) {
            for a in 0..3 {
                assert!(close(pt.stress[a], -p, 1e-9), "{:?}", pt.stress);
            }
            assert!(pt.stress[3..].iter().all(|&v| v.abs() < 1e-9 * p));
            assert!(pt.von_mises < 1e-9 * p);
            assert!(close(pt.mean_stress, -p, 1e-9));
        }
        // Corner displacement u = ε·x, ε = −p(1−2ν)/E.
        let eps = -p * (1.0 - 2.0 * NU) / E;
        let corner = b.node(1, 1, 1);
        for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
            assert!(close(res.displacement(corner, d).unwrap(), eps, 1e-9));
        }
    }

    /// Cantilever block 8×2×2 (8×2×2 Hex8), tip load in −z.
    /// Returns mean tip `uz`.
    fn cantilever_tip(integration: SolidIntegration, fix_rotations: bool) -> f64 {
        let (lx, ly, lz, p) = (8.0, 2.0, 2.0, 1.0e6);
        let mut b = hex_block(lx, ly, lz, 8, 2, 2, 0.0, integration);
        for k in 0..=b.nz {
            for j in 0..=b.ny {
                let n = b.node(0, j, k);
                for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
                    b.model.fix_dof(n, d, 0.0).unwrap();
                }
            }
        }
        if fix_rotations {
            for n in 0..b.model.n_nodes() {
                for d in [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
                    b.model.fix_dof(n, d, 0.0).unwrap();
                }
            }
        }
        // Equal-share tip load over the 3×3 tip nodes.
        let tip_nodes: Vec<usize> = (0..=b.nz)
            .flat_map(|k| (0..=b.ny).map(move |j| (j, k)))
            .map(|(j, k)| b.node(b.nx, j, k))
            .collect();
        for &n in &tip_nodes {
            b.model
                .add_nodal_load(n, 0.0, 0.0, -p / tip_nodes.len() as f64, 0.0, 0.0, 0.0)
                .unwrap();
        }
        let res = solve(&b.model);
        // Solid-only rotations stay (near) zero: penalty does not pollute.
        if !fix_rotations {
            let rmax = (0..b.model.n_nodes())
                .flat_map(|n| [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz].map(|d| (n, d)))
                .map(|(n, d)| res.displacement(n, d).unwrap().abs())
                .fold(0.0, f64::max);
            assert!(rmax < 1e-12, "solid-only rotation {rmax:e}");
        }
        tip_nodes
            .iter()
            .map(|&n| res.displacement(n, Dof3D::Uz).unwrap())
            .sum::<f64>()
            / tip_nodes.len() as f64
    }

    #[test]
    fn cantilever_block_vs_beam_theory() {
        let (lx, ly, lz, p): (f64, f64, f64, f64) = (8.0, 2.0, 2.0, 1.0e6);
        let i_yy = ly * lz.powi(3) / 12.0;
        let eb = p * lx.powi(3) / (3.0 * E * i_yy);
        // Timoshenko shear adds PL/(kGA), k = 5/6.
        let g = E / (2.0 * (1.0 + NU));
        let timo = eb + p * lx / ((5.0 / 6.0) * g * ly * lz);

        let full = -cantilever_tip(SolidIntegration::Full, false);
        println!("cantilever full: {full:e} EB {eb:e} ratio {:.4}", full / eb);
        // Fully-integrated Hex8 locks somewhat: within 15% of EB
        // (elasticity value is ~5% above EB from shear).
        assert!(
            (full / eb - 1.0).abs() < 0.15,
            "full tip {full:e} vs EB {eb:e} (Timoshenko {timo:e})"
        );

        let reduced = -cantilever_tip(SolidIntegration::Reduced, false);
        println!("cantilever reduced: {reduced:e} ratio {:.4}", reduced / eb);
        // Stabilized reduced integration: no hourglass collapse, within
        // 25% of EB.
        assert!(
            (reduced / eb - 1.0).abs() < 0.25,
            "reduced tip {reduced:e} vs EB {eb:e}"
        );

        // Rotational penalty does not pollute translations: fixing every
        // rotation gives the same tip deflection.
        let fixed_rot = -cantilever_tip(SolidIntegration::Full, true);
        assert!(close(full, fixed_rot, 1e-9), "{full:e} vs {fixed_rot:e}");
    }

    #[test]
    fn face_pressure_equilibrium() {
        // Pressure on the top face of a block fixed at x=0: reactions
        // balance force and moment of the resultant p·A at the face centre.
        let (lx, ly, lz, p) = (4.0, 2.0, 1.0, 2.0e6);
        let mut b = hex_block(lx, ly, lz, 4, 2, 1, 0.0, SolidIntegration::Full);
        for k in 0..=b.nz {
            for j in 0..=b.ny {
                let n = b.node(0, j, k);
                for d in Dof3D::ALL {
                    b.model.fix_dof(n, d, 0.0).unwrap();
                }
            }
        }
        for i in 0..b.nx {
            for j in 0..b.ny {
                let e = b.elem(i, j, b.nz - 1);
                b.model.add_solid_face_pressure(e, 1, p).unwrap(); // top
            }
        }
        let res = solve(&b.model);
        let area = lx * ly;
        let mut force = [0.0; 3];
        let mut moment = [0.0; 3];
        for n in 0..b.model.n_nodes() {
            let (x, y, z) = res.node_coords[n];
            let r = [
                res.reaction(n, Dof3D::Ux).unwrap(),
                res.reaction(n, Dof3D::Uy).unwrap(),
                res.reaction(n, Dof3D::Uz).unwrap(),
            ];
            let m = [
                res.reaction(n, Dof3D::Rx).unwrap(),
                res.reaction(n, Dof3D::Ry).unwrap(),
                res.reaction(n, Dof3D::Rz).unwrap(),
            ];
            for a in 0..3 {
                force[a] += r[a];
                moment[a] += m[a];
            }
            moment[0] += y * r[2] - z * r[1];
            moment[1] += z * r[0] - x * r[2];
            moment[2] += x * r[1] - y * r[0];
        }
        // Applied resultant (0,0,−pA) at (lx/2, ly/2, lz).
        assert!(close(force[2], p * area, 1e-9), "Rz {force:?}");
        assert!(force[0].abs() < 1e-9 * p * area && force[1].abs() < 1e-9 * p * area);
        assert!(close(moment[0], p * area * ly / 2.0, 1e-9), "Mx {moment:?}");
        assert!(
            close(moment[1], -p * area * lx / 2.0, 1e-9),
            "My {moment:?}"
        );
        assert!(moment[2].abs() < 1e-9 * p * area * lx);
    }

    #[test]
    fn self_weight_reaction() {
        let (lx, ly, lz, rho, g) = (3.0, 2.0, 1.5, 2500.0, 9.80665);
        let mut b = hex_block(lx, ly, lz, 3, 2, 2, rho, SolidIntegration::Full);
        for j in 0..=b.ny {
            for i in 0..=b.nx {
                let n = b.node(i, j, 0);
                for d in Dof3D::ALL {
                    b.model.fix_dof(n, d, 0.0).unwrap();
                }
            }
        }
        b.model.add_solid_self_weight([0.0, 0.0, -g]).unwrap();
        let res = solve(&b.model);
        let weight = rho * g * lx * ly * lz;
        let rz: f64 = (0..b.model.n_nodes())
            .map(|n| res.reaction(n, Dof3D::Uz).unwrap())
            .sum();
        assert!(close(rz, weight, 1e-9), "Rz {rz:e} vs weight {weight:e}");
        for d in [Dof3D::Ux, Dof3D::Uy] {
            let r: f64 = (0..b.model.n_nodes())
                .map(|n| res.reaction(n, d).unwrap())
                .sum();
            assert!(r.abs() < 1e-9 * weight);
        }
    }

    #[test]
    fn wedge_and_tet_models_solve() {
        // One wedge + one tet4 sharing the bottom triangle nodes is not
        // needed: each alone, fixed base, tip load — smoke test that
        // solid-only models of every kind solve with finite results.
        let mut model = FrameModel3D::new();
        for (x, y, z) in [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 1.0),
            (0.0, 1.0, 1.0),
        ] {
            model.add_node(x, y, z).unwrap();
        }
        model
            .add_solid(SolidElement3D::wedge6([0, 1, 2, 3, 4, 5], E, NU, 0.0).unwrap())
            .unwrap();
        for n in 0..3 {
            for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
                model.fix_dof(n, d, 0.0).unwrap();
            }
        }
        model.add_solid_face_pressure(0, 1, 1.0e6).unwrap();
        let res = solve(&model);
        assert_eq!(res.solid_results.len(), 1);
        assert!(res.solid_results[0].at_centroid.stress[2] < 0.0);
        assert!(res.displacements.iter().all(|v| v.is_finite()));

        // Tet10 cantilever-ish single element, base face fixed.
        let mut model = FrameModel3D::new();
        let corners = [
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
        ];
        for (x, y, z) in corners {
            model.add_node(x, y, z).unwrap();
        }
        for (a, b) in [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)] {
            let (xa, ya, za) = corners[a];
            let (xb, yb, zb) = corners[b];
            model
                .add_node(0.5 * (xa + xb), 0.5 * (ya + yb), 0.5 * (za + zb))
                .unwrap();
        }
        model
            .add_solid(SolidElement3D::tet10([0, 1, 2, 3, 4, 5, 6, 7, 8, 9], E, NU, 0.0).unwrap())
            .unwrap();
        // Fix face opposite node 3 (nodes 0,1,2,4,5,6).
        for n in [0, 1, 2, 4, 5, 6] {
            for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
                model.fix_dof(n, d, 0.0).unwrap();
            }
        }
        model
            .add_nodal_load(3, 0.0, 0.0, -1.0e5, 0.0, 0.0, 0.0)
            .unwrap();
        let res = solve(&model);
        assert!(res.displacement(3, Dof3D::Uz).unwrap() < 0.0);
        assert!(res.solid_results[0].volume > 0.0);
    }

    #[test]
    fn solid_load_validation_and_clear() {
        let mut b = hex_block(1.0, 1.0, 1.0, 1, 1, 1, 0.0, SolidIntegration::Full);
        assert!(b.model.add_solid_face_pressure(9, 0, 1.0).is_err());
        assert!(b.model.add_solid_face_pressure(0, 9, 1.0).is_err());
        assert!(b.model.add_solid_face_pressure(0, 0, f64::NAN).is_err());
        assert!(b.model.add_solid_self_weight([0.0, 0.0, f64::NAN]).is_err());
        b.model.add_solid_face_pressure(0, 1, 1.0).unwrap();
        assert_eq!(b.model.solid_loads().len(), 1);
        b.model.clear_solid_loads();
        assert!(b.model.solid_loads().is_empty());
        b.model.clear_solids();
        assert_eq!(b.model.n_solids(), 0);
        // Out-of-range node / inverted element rejected at add time.
        let bad = SolidElement3D::tet4([0, 1, 2, 99], E, NU, 0.0).unwrap();
        assert!(b.model.add_solid(bad).is_err());
    }
}
