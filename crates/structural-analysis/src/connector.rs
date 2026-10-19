//! **Connector** elements for 3-D models: two-node springs (elastic links),
//! grounded springs, and rigid links.
//!
//! These are the "connection" elements that sit between structural members:
//!
//! - [`SpringElement`] — a two-node **elastic link** with a diagonal stiffness
//!   `[kx, ky, kz, krx, kry, krz]` in its own local axes (axial along the
//!   element, transverse, and the three rotational directions).  Setting only
//!   `kx` gives a pure axial spring.
//! - **Grounded springs** — a nodal spring to ground on any of a node's six
//!   DOF, added directly to the global stiffness diagonal.
//! - **Rigid links** — a *master* node rigidly tied to one or more *slave*
//!   nodes (with an optional lever arm), implemented as master–slave DOF
//!   constraints `u_slave = C · u_master` and eliminated by an affine
//!   transformation before solving.
//!
//! ## Formulation
//!
//! With the affine master–slave reduction `u = T·u_i + c` (independent free
//! DOF `u_i`, known part `c` from supports and restrained masters), the system
//!
//! ```text
//! K_red = Tᵀ K T ,   f_red = Tᵀ (f − K c) ,   K_red u_i = f_red
//! ```
//!
//! is assembled and solved with the standard solver back-end, then expanded
//! back to the full DOF vector.  Reactions are `R = K·u − f`.
//!
//! ## Conventions
//!
//! - Global DOF: `[ux, uy, uz, rx, ry, rz]` per node; `dof(node, d) = 6·node + d`.
//! - Spring local axes follow the 3-D frame convention: `x̂` from `node_i` to
//!   `node_j`, `ẑ = normalize(x̂ × ref)`, `ŷ = ẑ × x̂`.
//! - Spring force component `c` (local) is `k_c · (uᵢ,c − uⱼ,c)` relative
//!   deformation times stiffness; for the axial component a stretched spring
//!   reports **tension positive**.
//!
//! ## Scope
//!
//! Linear elastic connectors; no dampers (no time-history dynamics), no friction
//! or nonlinear springs, and single-level rigid links (a slave cannot be a
//! master).

use crate::beam_fem::FemError;
use section_properties::fea::{
    SparseMatrix,
    solver::{SolverRegistry, SolverSelection},
};

/// `|x̂ × ref|` below this is treated as "parallel" (local frame undefined).
const PARALLEL_TOL: f64 = 1e-12;

/// Diagonal stiffness of a two-node elastic link, in its local axes.
///
/// Components not set default to `0.0` (no stiffness in that direction).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SpringStiffness {
    /// Axial (local x) stiffness, force/length.
    pub axial: f64,
    /// Local-y shear stiffness, force/length.
    pub shear_y: f64,
    /// Local-z shear stiffness, force/length.
    pub shear_z: f64,
    /// Torsional (local rx) stiffness, moment/rotation.
    pub torsion: f64,
    /// Local-y bending stiffness, moment/rotation.
    pub bending_y: f64,
    /// Local-z bending stiffness, moment/rotation.
    pub bending_z: f64,
}

impl SpringStiffness {
    /// A pure axial spring of stiffness `k`.
    pub fn axial(k: f64) -> Self {
        SpringStiffness {
            axial: k,
            ..Default::default()
        }
    }

    /// The six stiffnesses in local DOF order `[x, y, z, rx, ry, rz]`.
    pub fn diagonal(&self) -> [f64; 6] {
        [
            self.axial,
            self.shear_y,
            self.shear_z,
            self.torsion,
            self.bending_y,
            self.bending_z,
        ]
    }

    fn validate(&self) -> Result<(), FemError> {
        let d = self.diagonal();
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
        Ok(())
    }
}

/// Local axes `(x̂, ŷ, ẑ)` for a spring running from `pi` to `pj`, with the
/// given orientation reference vector.
///
/// Shared by [`ConnectorModel`] and the 3-D frame solver so both use identical
/// spring orientation conventions.
pub(crate) fn spring_local_axes(
    pi: [f64; 3],
    pj: [f64; 3],
    ref_vec: [f64; 3],
) -> Result<([f64; 3], [f64; 3], [f64; 3]), FemError> {
    let d = [pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]];
    let l = d[0].hypot(d[1]).hypot(d[2]);
    if l <= 0.0 {
        return Err(FemError::ZeroLengthMember(
            "spring has zero length".to_string(),
        ));
    }
    let x = [d[0] / l, d[1] / l, d[2] / l];
    let r = ref_vec;
    let cross = [
        x[1] * r[2] - x[2] * r[1],
        x[2] * r[0] - x[0] * r[2],
        x[0] * r[1] - x[1] * r[0],
    ];
    let cn = cross[0].hypot(cross[1]).hypot(cross[2]);
    let rn = r[0].hypot(r[1]).hypot(r[2]);
    if rn <= 0.0 || cn / rn < PARALLEL_TOL {
        return Err(FemError::InvalidInput(
            "spring ref_vec is parallel to (or zero along) its axis".to_string(),
        ));
    }
    let z = [cross[0] / cn, cross[1] / cn, cross[2] / cn];
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    Ok((x, y, z))
}

/// 12×12 global stiffness of a spring element (`Tᵀ K_local T`).
pub(crate) fn spring_global_stiffness(
    pi: [f64; 3],
    pj: [f64; 3],
    stiffness: &SpringStiffness,
    ref_vec: [f64; 3],
) -> Result<[[f64; 12]; 12], FemError> {
    let (x, y, z) = spring_local_axes(pi, pj, ref_vec)?;
    let r = [x, y, z];
    let mut t = [[0.0_f64; 12]; 12];
    for block in 0..4 {
        let off = block * 3;
        for a in 0..3 {
            for b in 0..3 {
                t[off + a][off + b] = r[a][b];
            }
        }
    }
    let kd = stiffness.diagonal();
    let mut kl = [[0.0_f64; 12]; 12];
    for c in 0..6 {
        kl[c][c] = kd[c];
        kl[6 + c][6 + c] = kd[c];
        kl[c][6 + c] = -kd[c];
        kl[6 + c][c] = -kd[c];
    }
    let mut kg = [[0.0_f64; 12]; 12];
    for a in 0..12 {
        for b in 0..12 {
            let mut sum = 0.0;
            for c in 0..12 {
                for e in 0..12 {
                    sum += t[c][a] * kl[c][e] * t[e][b];
                }
            }
            kg[a][b] = sum;
        }
    }
    Ok(kg)
}

/// Local spring force components `[f64; 6]` for one element, given the global
/// displacement of its two nodes (translation + rotation).
pub(crate) fn spring_local_force(
    pi: [f64; 3],
    pj: [f64; 3],
    stiffness: &SpringStiffness,
    ref_vec: [f64; 3],
    ui: [f64; 6],
    uj: [f64; 6],
) -> Result<[f64; 6], FemError> {
    let (x, y, z) = spring_local_axes(pi, pj, ref_vec)?;
    let r = [x, y, z];
    let mut ul_i = [0.0_f64; 6];
    let mut ul_j = [0.0_f64; 6];
    for c in 0..6 {
        for a in 0..3 {
            ul_i[c] += r[c % 3][a] * ui[(c / 3) * 3 + a];
            ul_j[c] += r[c % 3][a] * uj[(c / 3) * 3 + a];
        }
    }
    let kd = stiffness.diagonal();
    let mut force = [0.0_f64; 6];
    for c in 0..6 {
        force[c] = kd[c] * (ul_j[c] - ul_i[c]);
    }
    Ok(force)
}

/// A two-node elastic-link (spring) element.
#[derive(Debug, Clone)]
pub struct SpringElement {
    node_i: usize,
    node_j: usize,
    stiffness: SpringStiffness,
    ref_vec: [f64; 3],
}

impl SpringElement {
    /// Node `i`.
    pub fn node_i(&self) -> usize {
        self.node_i
    }

    /// Node `j`.
    pub fn node_j(&self) -> usize {
        self.node_j
    }

    /// The element's local-diagonal stiffness.
    pub fn stiffness(&self) -> SpringStiffness {
        self.stiffness
    }

    /// The reference vector defining the local transverse axes.
    pub fn ref_vec(&self) -> [f64; 3] {
        self.ref_vec
    }
}

/// A rigid link between a master node and a slave node.
#[derive(Debug, Clone)]
pub struct RigidLink {
    master: usize,
    slave: usize,
    /// Lever arm `slave_position − master_position` (global).
    offset: [f64; 3],
}

impl RigidLink {
    /// Master node index.
    pub fn master(&self) -> usize {
        self.master
    }

    /// Slave node index.
    pub fn slave(&self) -> usize {
        self.slave
    }

    /// Lever arm from the master to the slave (global).
    pub fn offset(&self) -> [f64; 3] {
        self.offset
    }
}

/// Result of a connector-model analysis.
#[derive(Debug, Clone)]
pub struct ConnectorAnalysisResult {
    /// Nodal displacements `[ux, uy, uz, rx, ry, rz]` (global).
    pub displacements: Vec<[f64; 6]>,
    /// Nodal reactions `R = K·u − f` (global); support reactions at restrained
    /// DOF, the spring/rigid-link force elsewhere.
    pub reactions: Vec<[f64; 6]>,
    /// Local diagonal spring force per two-node spring element.
    pub spring_forces: Vec<[f64; 6]>,
    /// Ground-spring force `−k·u` per grounded spring.
    pub ground_spring_forces: Vec<f64>,
    /// Name of the linear-solver backend used.
    pub solver_name: String,
}

/// A 3-D connector model: nodes joined by springs and/or rigid links.
#[derive(Debug, Clone)]
pub struct ConnectorModel {
    nodes: Vec<[f64; 3]>,
    springs: Vec<SpringElement>,
    /// Grounded springs as `(node, dof, stiffness)`.
    ground_springs: Vec<(usize, usize, f64)>,
    rigid_links: Vec<RigidLink>,
    /// Per node, per DOF: `None` = free, `Some(v)` = prescribed to `v`.
    restraints: Vec<[Option<f64>; 6]>,
    /// Nodal loads `[Fx, Fy, Fz, Mx, My, Mz]`.
    loads: Vec<[f64; 6]>,
    solver: SolverSelection,
}

impl Default for ConnectorModel {
    fn default() -> Self {
        Self::new()
    }
}

impl ConnectorModel {
    /// Create an empty model.
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            springs: Vec::new(),
            ground_springs: Vec::new(),
            rigid_links: Vec::new(),
            restraints: Vec::new(),
            loads: Vec::new(),
            solver: SolverSelection::Auto,
        }
    }

    /// Number of nodes.
    pub fn n_nodes(&self) -> usize {
        self.nodes.len()
    }

    /// Number of two-node spring elements.
    pub fn n_springs(&self) -> usize {
        self.springs.len()
    }

    /// Number of grounded springs.
    pub fn n_ground_springs(&self) -> usize {
        self.ground_springs.len()
    }

    /// Number of rigid links.
    pub fn n_rigid_links(&self) -> usize {
        self.rigid_links.len()
    }

    /// Node coordinates.
    pub fn nodes(&self) -> &[[f64; 3]] {
        &self.nodes
    }

    /// The spring elements.
    pub fn springs(&self) -> &[SpringElement] {
        &self.springs
    }

    /// The rigid links.
    pub fn rigid_links(&self) -> &[RigidLink] {
        &self.rigid_links
    }

    /// Select the linear-solver backend.
    pub fn set_solver(&mut self, solver: SolverSelection) {
        self.solver = solver;
    }

    /// Add a node at `(x, y, z)`.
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
        self.restraints.push([None; 6]);
        self.loads.push([0.0; 6]);
        Ok(self.nodes.len() - 1)
    }

    /// Add a two-node spring element with local-diagonal `stiffness`.
    ///
    /// `ref_vec` defines the local transverse axes (see the module docs); use
    /// `[0.0, 0.0, 1.0]` when the element is not parallel to global Z.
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
        self.check_node(node_i)?;
        self.check_node(node_j)?;
        if node_i == node_j {
            return Err(FemError::InvalidModel(
                "spring element needs two distinct nodes".to_string(),
            ));
        }
        stiffness.validate()?;
        self.springs.push(SpringElement {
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
        self.check_node(node)?;
        if dof > 5 {
            return Err(FemError::InvalidInput(format!(
                "dof must be 0..=5, got {dof}"
            )));
        }
        if !stiffness.is_finite() || stiffness <= 0.0 {
            return Err(FemError::InvalidInput(format!(
                "ground-spring stiffness must be finite and positive, got {stiffness}"
            )));
        }
        self.ground_springs.push((node, dof, stiffness));
        Ok(self.ground_springs.len() - 1)
    }

    /// Add a rigid link tying `slave` rigidly to `master`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if a node is out of range;
    /// [`FemError::InvalidModel`] if `master == slave`, or if a node is already
    /// used as a slave / a master is itself a slave (no chained links).
    pub fn add_rigid_link(&mut self, master: usize, slave: usize) -> Result<usize, FemError> {
        self.check_node(master)?;
        self.check_node(slave)?;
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
        let pi = self.nodes[master];
        let pj = self.nodes[slave];
        let offset = [pj[0] - pi[0], pj[1] - pi[1], pj[2] - pi[2]];
        self.rigid_links.push(RigidLink {
            master,
            slave,
            offset,
        });
        Ok(self.rigid_links.len() - 1)
    }

    /// Fix (restrain to zero) the selected axes of `node`.
    ///
    /// `axes[d] == true` fixes DOF `d` (`0..6`).  Fixing a DOF that is a rigid
    /// link slave is rejected at [`solve`](Self::solve).
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range.
    pub fn fix(&mut self, node: usize, axes: [bool; 6]) -> Result<(), FemError> {
        let r = self
            .restraints
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        for (d, fixed) in axes.iter().enumerate() {
            if *fixed {
                r[d] = Some(0.0);
            }
        }
        Ok(())
    }

    /// Prescribe a (non-zero) displacement at `node`/`dof`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] for a bad DOF or non-finite value.
    pub fn prescribe(&mut self, node: usize, dof: usize, value: f64) -> Result<(), FemError> {
        self.check_node(node)?;
        if dof > 5 {
            return Err(FemError::InvalidInput(format!(
                "dof must be 0..=5, got {dof}"
            )));
        }
        if !value.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "prescribed displacement must be finite, got {value}"
            )));
        }
        self.restraints[node][dof] = Some(value);
        Ok(())
    }

    /// Add a nodal load `[Fx, Fy, Fz, Mx, My, Mz]` at `node`.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidNode`] if `node` is out of range;
    /// [`FemError::InvalidInput`] if a component is not finite.
    pub fn nodal_load(&mut self, node: usize, load: [f64; 6]) -> Result<(), FemError> {
        let l = self
            .loads
            .get_mut(node)
            .ok_or_else(|| FemError::InvalidNode(format!("node {node} does not exist")))?;
        for (i, v) in load.iter().enumerate() {
            if !v.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "nodal load component {i} must be finite, got {v}"
                )));
            }
        }
        for d in 0..6 {
            l[d] += load[d];
        }
        Ok(())
    }

    fn check_node(&self, node: usize) -> Result<(), FemError> {
        if node >= self.nodes.len() {
            return Err(FemError::InvalidNode(format!(
                "node {node} does not exist (max {})",
                self.nodes.len().saturating_sub(1)
            )));
        }
        Ok(())
    }

    /// Total number of DOF (`6 · n_nodes`).
    pub fn n_dof(&self) -> usize {
        6 * self.nodes.len()
    }

    /// Assemble and solve the linear-static connector system.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidModel`] for an empty model, a singular reduced system,
    /// or a rigid link whose slave DOF is restrained;
    /// [`FemError::SolverError`] from the back-end otherwise.
    pub fn solve(&self) -> Result<ConnectorAnalysisResult, FemError> {
        if self.nodes.is_empty() {
            return Err(FemError::InvalidModel("model has no nodes".to_string()));
        }
        if self.springs.is_empty() && self.ground_springs.is_empty() && self.rigid_links.is_empty()
        {
            return Err(FemError::InvalidModel(
                "model has no connectors (springs or rigid links)".to_string(),
            ));
        }
        let n_dof = self.n_dof();

        // ── Rigid-link topology: slaves must not be restrained. ─────────
        let mut is_slave = vec![false; n_dof];
        for link in &self.rigid_links {
            for d in 0..6 {
                if self.restraints[link.slave][d].is_some() {
                    return Err(FemError::InvalidModel(format!(
                        "rigid-link slave node {} has restrained DOF {d}",
                        link.slave
                    )));
                }
                is_slave[6 * link.slave + d] = true;
            }
        }

        // ── Assemble the full stiffness matrix. ─────────────────────────
        let mut k = SparseMatrix::new(n_dof);
        for s in &self.springs {
            let ke = self.spring_global_stiffness(s)?;
            let pi = s.node_i;
            let pj = s.node_j;
            for a in 0..6 {
                for b in 0..6 {
                    let v = ke[a][b];
                    if v != 0.0 {
                        k.add(6 * pi + a, 6 * pi + b, v);
                    }
                }
            }
            // Cross/right blocks.
            for a in 0..6 {
                for b in 0..6 {
                    let ij = ke[a][6 + b];
                    let ji = ke[6 + a][b];
                    let jj = ke[6 + a][6 + b];
                    if ij != 0.0 {
                        k.add(6 * pi + a, 6 * pj + b, ij);
                    }
                    if ji != 0.0 {
                        k.add(6 * pj + a, 6 * pi + b, ji);
                    }
                    if jj != 0.0 {
                        k.add(6 * pj + a, 6 * pj + b, jj);
                    }
                }
            }
        }
        for &(node, dof, ks) in &self.ground_springs {
            k.add(6 * node + dof, 6 * node + dof, ks);
        }
        k.compress();

        // ── Load vector. ────────────────────────────────────────────────
        let mut f_global = vec![0.0_f64; n_dof];
        for (node, load) in self.loads.iter().enumerate() {
            for d in 0..6 {
                f_global[6 * node + d] = load[d];
            }
        }

        // ── Master–slave transformation: u = T·u_i + c. ─────────────────
        let mut c = vec![0.0_f64; n_dof];
        let mut trow: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n_dof];
        let mut indep_index = vec![usize::MAX; n_dof];
        let mut indep: Vec<usize> = Vec::new();
        for node in 0..self.nodes.len() {
            for d in 0..6 {
                let g = 6 * node + d;
                if is_slave[g] {
                    continue;
                }
                match self.restraints[node][d] {
                    Some(v) => c[g] = v,
                    None => {
                        indep_index[g] = indep.len();
                        indep.push(g);
                        trow[g].push((indep_index[g], 1.0));
                    }
                }
            }
        }
        for link in &self.rigid_links {
            let cons = rigid_constraint(link.offset);
            for kk in 0..6 {
                let gs = 6 * link.slave + kk;
                for j in 0..6 {
                    let gm = 6 * link.master + j;
                    let coef = cons[kk][j];
                    if coef == 0.0 {
                        continue;
                    }
                    match self.restraints[link.master][j] {
                        Some(v) => c[gs] += coef * v,
                        None => {
                            let ia = indep_index[gm];
                            debug_assert!(ia != usize::MAX);
                            trow[gs].push((ia, coef));
                        }
                    }
                }
            }
        }

        let n_indep = indep.len();
        let solver_name;
        let mut u = c.clone();
        if n_indep == 0 {
            solver_name = "(no free DOFs)".to_string();
        } else {
            // K_red = Tᵀ K T.
            let row_ptr = k.row_ptr().to_vec();
            let csr_cols = k.csr_cols().to_vec();
            let csr_vals = k.csr_vals().to_vec();
            let mut k_red = SparseMatrix::new(n_indep);
            for a in 0..n_dof {
                if trow[a].is_empty() {
                    continue;
                }
                for idx in row_ptr[a]..row_ptr[a + 1] {
                    let b = csr_cols[idx];
                    if trow[b].is_empty() {
                        continue;
                    }
                    let val = csr_vals[idx];
                    for &(ia, ca) in &trow[a] {
                        for &(ib, cb) in &trow[b] {
                            k_red.add(ia, ib, ca * cb * val);
                        }
                    }
                }
            }
            k_red.compress();

            // f_red = Tᵀ (f − K c).
            let kc = k.matvec(&c);
            let mut f_red = vec![0.0_f64; n_indep];
            for a in 0..n_dof {
                if trow[a].is_empty() {
                    continue;
                }
                let fe = f_global[a] - kc[a];
                for &(ia, ca) in &trow[a] {
                    f_red[ia] += ca * fe;
                }
            }

            let registry = SolverRegistry::default();
            let mut solver = registry
                .create_selected(&k_red, &self.solver)
                .map_err(FemError::from)?;
            solver_name = solver.name().to_string();
            solver.factor(&k_red)?;
            let u_indep = solver.solve(&f_red)?;
            if u_indep.iter().any(|v| !v.is_finite()) {
                return Err(FemError::InvalidModel(
                    "linear solve produced non-finite displacements".to_string(),
                ));
            }
            for a in 0..n_dof {
                for &(ia, ca) in &trow[a] {
                    u[a] += ca * u_indep[ia];
                }
            }
        }

        // ── Reactions R = K·u − f, and connector forces. ────────────────
        let ku = k.matvec(&u);
        let displacements: Vec<[f64; 6]> = (0..self.nodes.len())
            .map(|n| {
                let mut v = [0.0; 6];
                v.copy_from_slice(&u[6 * n..6 * n + 6]);
                v
            })
            .collect();
        let reactions: Vec<[f64; 6]> = (0..self.nodes.len())
            .map(|n| {
                let mut v = [0.0; 6];
                for d in 0..6 {
                    v[d] = ku[6 * n + d] - f_global[6 * n + d];
                }
                v
            })
            .collect();

        let mut spring_forces = Vec::with_capacity(self.springs.len());
        for s in &self.springs {
            spring_forces.push(self.spring_force(s, &u)?);
        }
        let ground_spring_forces: Vec<f64> = self
            .ground_springs
            .iter()
            .map(|&(node, dof, ks)| -ks * u[6 * node + dof])
            .collect();

        Ok(ConnectorAnalysisResult {
            displacements,
            reactions,
            spring_forces,
            ground_spring_forces,
            solver_name,
        })
    }

    /// 12×12 global stiffness of a spring element (`Tᵀ K_local T`).
    fn spring_global_stiffness(&self, s: &SpringElement) -> Result<[[f64; 12]; 12], FemError> {
        spring_global_stiffness(
            self.nodes[s.node_i],
            self.nodes[s.node_j],
            &s.stiffness,
            s.ref_vec,
        )
    }

    /// Local spring force components `[f64;6]` for one element.
    fn spring_force(&self, s: &SpringElement, u: &[f64]) -> Result<[f64; 6], FemError> {
        let mut ui = [0.0_f64; 6];
        let mut uj = [0.0_f64; 6];
        ui.copy_from_slice(&u[6 * s.node_i..6 * s.node_i + 6]);
        uj.copy_from_slice(&u[6 * s.node_j..6 * s.node_j + 6]);
        spring_local_force(
            self.nodes[s.node_i],
            self.nodes[s.node_j],
            &s.stiffness,
            s.ref_vec,
            ui,
            uj,
        )
    }
}

/// 6×6 master→slave constraint for a lever arm `r` (slave − master): the slave
/// DOF are `u_s = C·u_m`, with `t_s = t_m + θ_m × r` and `θ_s = θ_m`.
fn rigid_constraint(r: [f64; 3]) -> [[f64; 6]; 6] {
    let [rx, ry, rz] = r;
    // t_s = t_m + θ × r.
    [
        [1.0, 0.0, 0.0, 0.0, rz, -ry],
        [0.0, 1.0, 0.0, -rz, 0.0, rx],
        [0.0, 0.0, 1.0, ry, -rx, 0.0],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axial_spring_between_nodes() {
        let mut m = ConnectorModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_spring(a, b, SpringStiffness::axial(1000.0), [0.0, 0.0, 1.0])
            .unwrap();
        m.fix(a, [true; 6]).unwrap();
        // Guided at `b`: free only along the spring axis.
        m.fix(b, [false, true, true, true, true, true]).unwrap();
        m.nodal_load(b, [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();

        let res = m.solve().unwrap();
        // u = F/k.
        assert!((res.displacements[b][0] - 0.1).abs() < 1e-12);
        assert_eq!(res.spring_forces.len(), 1);
        // Tension positive.
        assert!((res.spring_forces[0][0] - 100.0).abs() < 1e-9);
        // Reaction at the fixed node balances the load.
        assert!((res.reactions[a][0] + 100.0).abs() < 1e-9);
    }

    #[test]
    fn grounded_spring_restrains_a_dof() {
        let mut m = ConnectorModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_ground_spring(a, 0, 500.0).unwrap();
        // Guided: free only along the sprung axis.
        m.fix(a, [false, true, true, true, true, true]).unwrap();
        m.nodal_load(a, [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();

        let res = m.solve().unwrap();
        assert!((res.displacements[a][0] - 0.2).abs() < 1e-12);
        // Ground-spring force balances the applied load.
        assert!((res.ground_spring_forces[0] + 100.0).abs() < 1e-9);
        // A spring-supported DOF is in equilibrium, so its reaction is ~0.
        assert!(res.reactions[a][0].abs() < 1e-9);
    }

    #[test]
    fn rigid_link_couples_translation() {
        let mut m = ConnectorModel::new();
        let master = m.add_node(0.0, 0.0, 0.0).unwrap();
        let slave = m.add_node(0.0, 0.0, 0.0).unwrap();
        m.add_rigid_link(master, slave).unwrap();
        // Ground spring on the master only; load the slave.
        m.add_ground_spring(master, 0, 800.0).unwrap();
        // Suppress the other master DOF with ground springs/rotations.
        for d in 1..6 {
            m.add_ground_spring(master, d, 1.0e9).unwrap();
        }
        m.nodal_load(slave, [160.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            .unwrap();

        let res = m.solve().unwrap();
        // Slave translation equals the master's (zero lever arm).
        assert!((res.displacements[master][0] - 0.2).abs() < 1e-9);
        assert!((res.displacements[slave][0] - 0.2).abs() < 1e-9);
    }

    #[test]
    fn rigid_link_offset_transmits_rotation() {
        let mut m = ConnectorModel::new();
        let master = m.add_node(0.0, 0.0, 0.0).unwrap();
        let slave = m.add_node(1.0, 0.0, 0.0).unwrap();
        m.add_rigid_link(master, slave).unwrap();
        // Master translations fixed; only Rz free, restrained by a rotational
        // ground spring.
        m.fix(master, [true, true, true, true, true, false])
            .unwrap();
        m.add_ground_spring(master, 5, 1000.0).unwrap();
        m.nodal_load(master, [0.0, 0.0, 0.0, 0.0, 0.0, 100.0])
            .unwrap();

        let res = m.solve().unwrap();
        // θz = M/k = 0.1; the slave at (1,0,0) then translates uy = θz.
        assert!((res.displacements[master][5] - 0.1).abs() < 1e-12);
        assert!((res.displacements[slave][1] - 0.1).abs() < 1e-12);
        // And it inherits the master rotation.
        assert!((res.displacements[slave][5] - 0.1).abs() < 1e-12);
        // No out-of-plane coupling.
        assert!(res.displacements[slave][2].abs() < 1e-12);
    }

    #[test]
    fn transverse_spring_stiffness_uses_local_frame() {
        // For an element along global X with ref +Z, the local axes are
        // x = +X, y = +Z, z = −Y, so `shear_y` acts along global Z.
        let mut m = ConnectorModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        let mut ks = SpringStiffness::default();
        ks.shear_y = 250.0;
        m.add_spring(a, b, ks, [0.0, 0.0, 1.0]).unwrap();
        m.fix(a, [true; 6]).unwrap();
        // Guided at `b`: free only in global Z (= local y).
        m.fix(b, [true, true, false, true, true, true]).unwrap();
        m.nodal_load(b, [0.0, 0.0, 50.0, 0.0, 0.0, 0.0]).unwrap();

        let res = m.solve().unwrap();
        assert!((res.displacements[b][2] - 0.2).abs() < 1e-12);
        assert!((res.spring_forces[0][1] - 50.0).abs() < 1e-9);
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        let mut m = ConnectorModel::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(1.0, 0.0, 0.0).unwrap();
        // Zero stiffness.
        assert!(matches!(
            m.add_spring(a, b, SpringStiffness::default(), [0.0, 0.0, 1.0]),
            Err(FemError::InvalidInput(_))
        ));
        // Same node.
        assert!(matches!(
            m.add_spring(a, a, SpringStiffness::axial(1.0), [0.0, 0.0, 1.0]),
            Err(FemError::InvalidModel(_))
        ));
        // Empty model.
        let empty = ConnectorModel::new();
        assert!(matches!(empty.solve(), Err(FemError::InvalidModel(_))));

        // Spring axis parallel to ref_vec.
        let mut s = ConnectorModel::new();
        let p = s.add_node(0.0, 0.0, 0.0).unwrap();
        let q = s.add_node(1.0, 0.0, 0.0).unwrap();
        s.add_spring(p, q, SpringStiffness::axial(1.0), [1.0, 0.0, 0.0])
            .unwrap();
        s.fix(p, [true; 6]).unwrap();
        assert!(matches!(s.solve(), Err(FemError::InvalidInput(_))));

        // Restrained rigid-link slave.
        let mut r = ConnectorModel::new();
        let mm = r.add_node(0.0, 0.0, 0.0).unwrap();
        let sl = r.add_node(1.0, 0.0, 0.0).unwrap();
        r.add_rigid_link(mm, sl).unwrap();
        r.fix(sl, [true, false, false, false, false, false])
            .unwrap();
        r.fix(mm, [true; 6]).unwrap();
        assert!(matches!(r.solve(), Err(FemError::InvalidModel(_))));

        // Chained rigid link.
        let mut c = ConnectorModel::new();
        let n0 = c.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = c.add_node(1.0, 0.0, 0.0).unwrap();
        let n2 = c.add_node(2.0, 0.0, 0.0).unwrap();
        c.add_rigid_link(n0, n1).unwrap();
        assert!(matches!(
            c.add_rigid_link(n1, n2),
            Err(FemError::InvalidModel(_))
        ));
    }
}
