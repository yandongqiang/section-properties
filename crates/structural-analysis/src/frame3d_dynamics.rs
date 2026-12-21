//! Civil NX P6 — eigenvalue (modal), linear buckling, P-Δ and response
//! spectrum analysis for [`FrameModel3D`].
//!
//! # Methods
//!
//! * **Mass matrix** — consistent (Przemieniecki, no rotary inertia of
//!   bending; torsional inertia `ρ·Ip`) or lumped (`m̄L/2` translations per
//!   end) element masses, carried through the same `Tᵀ·M·T`, rigid end
//!   offset and node-axis transformations as the stiffness, plus nodal
//!   masses.
//! * **Geometric stiffness** — the classical 3-D frame `K_G(N)` (cubic
//!   bending shape functions, torsion `N·Ip/(A·L)`), tension positive.  End
//!   releases condense `K + K_G` jointly.
//! * **Eigen solver** — default: shift-invert block Lanczos
//!   ([`EigenMethod::Lanczos`], see `frame3d_lanczos.rs`) on
//!   `Op = (K − σM)⁻¹M` (buckling: `K⁻¹(−K_G)`) with full
//!   re-orthogonalisation, thick restarts and purification, followed by a
//!   Sturm sequence check; missed modes trigger a deflated restart until the
//!   count agrees.  Alternative / automatic fallback: subspace iteration
//!   (Bathe) on `B·x = μ·K·x` ([`EigenMethod::Subspace`]).  Both use the
//!   sparse factorisation of the reduced system (rigid links eliminated
//!   exactly, restrained DOFs removed); the subspace projected problem is
//!   solved by whitening `K_r` (Jacobi), so a rank-deficient `B` (few
//!   masses, or an indefinite `−K_G`) is handled.  Modal: `μ = 1/ω²`;
//!   buckling: `μ = 1/λ` with `B = −K_G`.
//! * **P-Δ** — fixed-point iteration on the member axial forces of a load
//!   combination; every load case is then solved with `K + K_G(N)`.
//! * **Response spectrum** — per-mode static responses
//!   `u_i = Γ_i·S_a(T_i)/ω_i²·φ_i`, combined component-wise by SRSS or CQC
//!   (Der Kiureghian correlation coefficients).
//!
//! Modal and buckling results carry a Sturm sequence check ([`SturmCheck`]):
//! the inertia of `K − σM` (`K − λ·B`) at a shift just above the highest
//! returned eigenvalue proves that no lower mode was skipped.

use super::lanczos::{LanczosParams, Wanted, block_lanczos};
use super::{
    DependentDofs, FemError, FrameAnalysisResult3D, FrameElement3D, FrameModel3D, FrameSolver3D,
    reduce_by_constraints,
};
use section_properties::fea::{
    SparseMatrix,
    solver::{LinearSolver, SolverRegistry, SolverSelection},
};

// ---------------------------------------------------------------------------
// Element matrices
// ---------------------------------------------------------------------------

impl FrameElement3D {
    /// Local geometric stiffness of the axial force `n` (tension +) over the
    /// flexible length `l`.  Tapered members use the mean `Ip/A` for the
    /// torsional term (the bending terms do not depend on the section).
    pub fn geometric_stiffness_local(&self, n: f64, l: f64) -> [[f64; 12]; 12] {
        let s = &self.section;
        let mut ip_a = (s.iy + s.iz) / s.area;
        if let Some(t) = &self.taper {
            let sj = &t.section_j;
            ip_a = 0.5 * (ip_a + (sj.iy + sj.iz) / sj.area);
        }
        geometric_local(n, l, ip_a)
    }

    /// Local element mass matrix for a line mass `mbar` (kg/m) and
    /// torsional mass `mbar·Ip/A`.
    pub fn mass_local(&self, mbar: f64, l: f64, consistent: bool) -> [[f64; 12]; 12] {
        let s = &self.section;
        let mut ip_a = (s.iy + s.iz) / s.area;
        if let Some(t) = &self.taper {
            let sj = &t.section_j;
            ip_a = 0.5 * (ip_a + (sj.iy + sj.iz) / sj.area);
        }
        mass_local(mbar, l, ip_a, consistent)
    }
}

fn geometric_local(n: f64, l: f64, ip_a: f64) -> [[f64; 12]; 12] {
    let c = n / l;
    let g = [
        [6.0 / 5.0, l / 10.0, -6.0 / 5.0, l / 10.0],
        [l / 10.0, 2.0 * l * l / 15.0, -l / 10.0, -l * l / 30.0],
        [-6.0 / 5.0, -l / 10.0, 6.0 / 5.0, -l / 10.0],
        [l / 10.0, -l * l / 30.0, -l / 10.0, 2.0 * l * l / 15.0],
    ];
    let mut k = [[0.0; 12]; 12];
    bending_blocks(&mut k, &g, c);
    k[3][3] = c * ip_a;
    k[9][9] = c * ip_a;
    k[3][9] = -c * ip_a;
    k[9][3] = -c * ip_a;
    k
}

/// Scatter a 4×4 bending block into the v–θz (1, 5, 7, 11) plane and,
/// with the θy = −dw/dx sign flips, the w–θy (2, 4, 8, 10) plane.
fn bending_blocks(k: &mut [[f64; 12]; 12], g: &[[f64; 4]; 4], c: f64) {
    let v = [1, 5, 7, 11];
    let w = [2, 4, 8, 10];
    let s = [1.0, -1.0, 1.0, -1.0];
    for a in 0..4 {
        for b in 0..4 {
            k[v[a]][v[b]] = c * g[a][b];
            k[w[a]][w[b]] = c * s[a] * s[b] * g[a][b];
        }
    }
}

fn mass_local(mbar: f64, l: f64, ip_a: f64, consistent: bool) -> [[f64; 12]; 12] {
    let mut m = [[0.0; 12]; 12];
    let tot = mbar * l;
    if !consistent {
        for d in [0, 1, 2, 6, 7, 8] {
            m[d][d] = tot / 2.0;
        }
        return m;
    }
    let ax = tot / 6.0;
    m[0][0] = 2.0 * ax;
    m[6][6] = 2.0 * ax;
    m[0][6] = ax;
    m[6][0] = ax;
    let tr = tot * ip_a / 6.0;
    m[3][3] = 2.0 * tr;
    m[9][9] = 2.0 * tr;
    m[3][9] = tr;
    m[9][3] = tr;
    let g = [
        [156.0, 22.0 * l, 54.0, -13.0 * l],
        [22.0 * l, 4.0 * l * l, 13.0 * l, -3.0 * l * l],
        [54.0, 13.0 * l, 156.0, -22.0 * l],
        [-13.0 * l, -3.0 * l * l, -22.0 * l, 4.0 * l * l],
    ];
    bending_blocks(&mut m, &g, tot / 420.0);
    m
}

// ---------------------------------------------------------------------------
// Mass input
// ---------------------------------------------------------------------------

/// Mass definition for a modal analysis.
#[derive(Debug, Clone, Default)]
pub struct MassInput {
    /// Distributed line mass per member (kg/m), indexed like the members;
    /// empty or shorter = no distributed mass for the remaining members.
    pub member_line_mass: Vec<f64>,
    /// Consistent (true) or lumped (false) element masses.
    pub consistent: bool,
    /// Global translational directions the distributed masses act in
    /// (`[X, Y, Z]`); `[true; 3]` for a full 3-D mass.
    pub directions: [bool; 3],
    /// Nodal masses `(node, [mX, mY, mZ, IX, IY, IZ])` in global axes.
    pub nodal: Vec<(usize, [f64; 6])>,
}

impl FrameModel3D {
    /// Assemble the full (node-frame) mass matrix.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] for negative / non-finite masses or an
    /// out-of-range node; geometry errors as for the stiffness.
    pub fn mass_matrix(&self, mass: &MassInput) -> Result<SparseMatrix, FemError> {
        let n_dof = self.n_dof();
        let mut mm = SparseMatrix::new(n_dof);
        for (mi, m) in self.members.iter().enumerate() {
            let mbar = mass.member_line_mass.get(mi).copied().unwrap_or(0.0);
            if !mbar.is_finite() || mbar < 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "member {mi}: line mass must be finite and ≥ 0, got {mbar}"
                )));
            }
            if mbar == 0.0 {
                continue;
            }
            let (pi, pj) =
                m.flexible_ends(self.nodes[m.node_i].coords(), self.nodes[m.node_j].coords());
            let l = m.length(pi, pj);
            let ml = m.mass_local(mbar, l, mass.consistent);
            let t = m.transformation_matrix(pi, pj)?;
            let mut mg = super::congruence(&t, &ml);
            // Direction mask on the global translations.
            for (d, on) in mass.directions.iter().enumerate() {
                if !on {
                    for off in [d, 6 + d] {
                        for c in 0..12 {
                            mg[off][c] = 0.0;
                            mg[c][off] = 0.0;
                        }
                    }
                }
            }
            if m.has_offsets() {
                mg = super::congruence(&super::rigid_arm_h(m.offsets[0], m.offsets[1]), &mg);
            }
            let mg = self.rotate_pair_matrix(m.node_i, m.node_j, mg);
            self.scatter(&mut mm, m.node_i, m.node_j, &mg);
        }
        self.assemble_shell_mass(&mut mm, mass.consistent, mass.directions)?;
        self.assemble_solid_mass(&mut mm, mass.consistent, mass.directions)?;
        for &(node, v) in &mass.nodal {
            self.check_node(node)?;
            if v.iter().any(|x| !x.is_finite() || *x < 0.0) {
                return Err(FemError::InvalidInput(format!(
                    "node {node}: nodal masses must be finite and ≥ 0"
                )));
            }
            let r =
                self.node_axes(node)
                    .unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
            for blk in 0..2 {
                // R·diag(v)·Rᵀ
                for a in 0..3 {
                    for c in 0..3 {
                        let val: f64 = (0..3).map(|k| r[a][k] * v[blk * 3 + k] * r[c][k]).sum();
                        if val != 0.0 {
                            mm.add(
                                self.dof_index(node, blk * 3 + a),
                                self.dof_index(node, blk * 3 + c),
                                val,
                            );
                        }
                    }
                }
            }
        }
        mm.compress();
        Ok(mm)
    }

    /// Assemble the full (node-frame) geometric stiffness `K_G(N)`.
    /// Released members contribute `cond(K + K_G) − cond(K)`.
    ///
    /// # Errors
    ///
    /// Wrong `axial` length / geometry errors.
    pub fn geometric_stiffness(&self, axial: &[f64]) -> Result<SparseMatrix, FemError> {
        if axial.len() != self.members.len() {
            return Err(FemError::InvalidInput(format!(
                "axial force vector has {} entries for {} members",
                axial.len(),
                self.members.len()
            )));
        }
        let mut kg = SparseMatrix::new(self.n_dof());
        for (mi, m) in self.members.iter().enumerate() {
            let n = axial[mi];
            if n == 0.0 {
                continue;
            }
            let (pi, pj) =
                m.flexible_ends(self.nodes[m.node_i].coords(), self.nodes[m.node_j].coords());
            let l = m.length(pi, pj);
            let local = if m.releases() == super::EndReleases3D::none() {
                m.geometric_stiffness_local(n, l)
            } else {
                let k = m.local_stiffness(pi, pj)?;
                let g = m.geometric_stiffness_local(n, l);
                let mut kk = k;
                for a in 0..12 {
                    for b in 0..12 {
                        kk[a][b] += g[a][b];
                    }
                }
                let c1 = m.condense_matrix(kk);
                let c0 = m.condense_matrix(k);
                let mut out = [[0.0; 12]; 12];
                for a in 0..12 {
                    for b in 0..12 {
                        out[a][b] = c1[a][b] - c0[a][b];
                    }
                }
                out
            };
            let g = self.local_to_assembly(m, &local, pi, pj)?;
            self.scatter(&mut kg, m.node_i, m.node_j, &g);
        }
        kg.compress();
        Ok(kg)
    }

    /// Rigid-body influence vectors (node frames) for the six global
    /// directions `TX, TY, TZ, RX, RY, RZ` (rotations about the origin).
    pub(super) fn influence_vectors(&self) -> [Vec<f64>; 6] {
        let n = self.n_dof();
        let mut out: [Vec<f64>; 6] = std::array::from_fn(|_| vec![0.0; n]);
        for (ni, node) in self.nodes.iter().enumerate() {
            let p = [node.x, node.y, node.z];
            let r =
                self.node_axes(ni)
                    .unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
            for (d, vec) in out.iter_mut().enumerate() {
                let mut g = [0.0; 6];
                if d < 3 {
                    g[d] = 1.0;
                } else {
                    let mut e = [0.0; 3];
                    e[d - 3] = 1.0;
                    // translation = e × p, rotation = e
                    g[0] = e[1] * p[2] - e[2] * p[1];
                    g[1] = e[2] * p[0] - e[0] * p[2];
                    g[2] = e[0] * p[1] - e[1] * p[0];
                    g[3..6].copy_from_slice(&e);
                }
                for blk in 0..2 {
                    for a in 0..3 {
                        vec[ni * 6 + blk * 3 + a] =
                            (0..3).map(|k| r[a][k] * g[blk * 3 + k]).sum::<f64>();
                    }
                }
            }
        }
        out
    }
}

// ---------------------------------------------------------------------------
// Reduced (free, independent) system
// ---------------------------------------------------------------------------

pub(super) struct Reduced {
    pub(super) free: Vec<usize>,
    g2f: Vec<Option<usize>>,
    dependent: DependentDofs,
}

impl Reduced {
    fn new(fixed: &[bool], dependent: &DependentDofs) -> Self {
        let n = fixed.len();
        let mut free = Vec::new();
        let mut g2f = vec![None; n];
        for i in 0..n {
            let dep = dependent.get(i).is_some_and(|d| d.is_some());
            if !fixed[i] && !dep {
                g2f[i] = Some(free.len());
                free.push(i);
            }
        }
        Self {
            free,
            g2f,
            dependent: dependent.clone(),
        }
    }

    /// `Cᵀ A C` restricted to the free DOFs.
    pub(super) fn matrix(&self, a: &SparseMatrix) -> SparseMatrix {
        let reduced;
        let a = if self.dependent.is_empty() {
            a
        } else {
            reduced = reduce_by_constraints(a, &vec![0.0; a.n], &self.dependent).0;
            &reduced
        };
        let (rp, cols, vals) = a.csr_data();
        let mut out = SparseMatrix::new(self.free.len());
        for (fi, &g) in self.free.iter().enumerate() {
            for idx in rp[g]..rp[g + 1] {
                if let Some(fj) = self.g2f[cols[idx]] {
                    if vals[idx] != 0.0 {
                        out.add(fi, fj, vals[idx]);
                    }
                }
            }
        }
        out.compress();
        out
    }

    /// Free values → full node-frame vector (restrained = 0, slaves filled).
    fn expand(&self, x: &[f64]) -> Vec<f64> {
        let mut u = vec![0.0; self.g2f.len()];
        for (fi, &g) in self.free.iter().enumerate() {
            u[g] = x[fi];
        }
        for (g, dep) in self.dependent.iter().enumerate() {
            if let Some(terms) = dep {
                u[g] = terms.iter().map(|&(a, c)| c * u[a]).sum();
            }
        }
        u
    }
}

impl FrameSolver3D {
    pub(super) fn reduced(&self) -> Reduced {
        Reduced::new(&self.fixed_dofs, &self.dependent)
    }

    /// The applied load vector in **global** axes (6 per node), including
    /// the equivalent nodal loads of member loads.  Used by "Loads to
    /// Masses".
    pub fn load_vector_global(&self) -> Vec<f64> {
        let mut f = self.f_full.clone();
        self.model.node_frame_to_global(&mut f);
        f
    }
}

// ---------------------------------------------------------------------------
// Dense helpers
// ---------------------------------------------------------------------------

/// Cyclic Jacobi eigen-decomposition of a symmetric matrix.  Returns
/// `(eigenvalues, eigenvectors as columns v[row][col])`.
// Dense symmetric Jacobi rotations: index loops mirror the textbook form.
#[allow(clippy::needless_range_loop)]
fn jacobi_eig(mut a: Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut v = vec![vec![0.0; n]; n];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _sweep in 0..100 {
        let mut off = 0.0;
        let mut diag = 0.0;
        for i in 0..n {
            diag += a[i][i] * a[i][i];
            for j in (i + 1)..n {
                off += a[i][j] * a[i][j];
            }
        }
        if off <= 1e-30 * diag.max(1e-300) {
            break;
        }
        for p in 0..n {
            for q in (p + 1)..n {
                let apq = a[p][q];
                if apq.abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let akp = a[k][p];
                    let akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let apk = a[p][k];
                    let aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for row in v.iter_mut() {
                    let vkp = row[p];
                    let vkq = row[q];
                    row[p] = c * vkp - s * vkq;
                    row[q] = s * vkp + c * vkq;
                }
            }
        }
    }
    ((0..n).map(|i| a[i][i]).collect(), v)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Deterministic pseudo-random vector (LCG) for subspace padding.
fn pseudo_random(n: usize, seed: u64) -> Vec<f64> {
    let mut s = seed
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (0..n)
        .map(|_| {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((s >> 11) as f64 / (1u64 << 53) as f64) - 0.5
        })
        .collect()
}

/// Eigen solver of the modal / buckling analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EigenMethod {
    /// Shift-invert block Lanczos with full re-orthogonalisation, thick
    /// restarts and a Sturm-verified completeness loop (default).  Falls
    /// back to [`EigenMethod::Subspace`] automatically if it does not
    /// converge.
    #[default]
    Lanczos,
    /// Subspace iteration (Bathe) with Sturm-triggered tighter re-runs.
    Subspace,
}

/// Options of the eigen solver.
#[derive(Debug, Clone, Copy)]
pub struct EigenOptions {
    /// Convergence tolerance: subspace — relative eigenvalue change per
    /// iteration; Lanczos — relative residual `‖Op·y − μ·y‖ / |μ|` of the
    /// shift-inverted operator (eigenvalue error ≈ tolerance²).
    pub tolerance: f64,
    /// Maximum number of iterations (subspace) / thick restarts (Lanczos).
    pub max_iterations: usize,
    /// Eigen solver.
    pub method: EigenMethod,
    /// Lanczos shift σ (rad²/s²) of `K − σM`; must lie below the lowest
    /// eigenvalue.  `None` = automatic: σ = 0, or a small negative shift
    /// when `K` is singular (free / rigid-body modes).  Ignored by
    /// buckling and by the subspace iteration.
    pub shift: Option<f64>,
}

impl Default for EigenOptions {
    fn default() -> Self {
        Self {
            tolerance: 1e-8,
            max_iterations: 300,
            method: EigenMethod::Lanczos,
            shift: None,
        }
    }
}

/// Lanczos block size (≥ 2 so that pairs of equal frequencies of
/// doubly-symmetric structures are found within one block; higher
/// multiplicities are recovered by the random fill / Sturm restarts).
const LANCZOS_BLOCK: usize = 3;
/// Maximum Sturm-triggered deflated Lanczos restarts.
const MAX_STURM_ROUNDS: usize = 8;

/// `a + f·b` (both symmetric, same size).
fn add_scaled(a: &SparseMatrix, b: &SparseMatrix, f: f64) -> SparseMatrix {
    let mut out = SparseMatrix::new(a.n);
    for (src, g) in [(a, 1.0), (b, f)] {
        if g == 0.0 {
            continue;
        }
        let (rp, cols, vals) = src.csr_data();
        for i in 0..src.n {
            for idx in rp[i]..rp[i + 1] {
                out.add(i, cols[idx], g * vals[idx]);
            }
        }
    }
    out.compress();
    out
}

/// Eigenpairs of a modal / buckling run in the reduced space, ascending
/// eigenvalue (modal) or ascending |λ| (buckling).
struct EigenRun {
    lambda: Vec<f64>,
    /// Modal: `φᵀMφ = 1`; buckling: arbitrary scaling.
    vectors: Vec<Vec<f64>>,
    iterations: usize,
    restarts: usize,
    retries: usize,
    converged: bool,
    method: EigenMethod,
    /// Last Sturm check of the returned set (Lanczos loop), if any.
    sturm: Option<SturmCheck>,
}

struct SubspaceOut {
    mu: Vec<f64>,
    x: Vec<Vec<f64>>,
    iterations: usize,
    converged: bool,
}

/// Largest `p` eigenpairs `μ` of `B·x = μ·K·x` (K SPD), `xᵀKx = 1`.
fn subspace_iteration(
    k: &SparseMatrix,
    b: &SparseMatrix,
    p: usize,
    opts: EigenOptions,
    selection: &SolverSelection,
) -> Result<SubspaceOut, FemError> {
    let n = k.n;
    if n == 0 {
        return Err(FemError::InvalidModel(
            "no free degrees of freedom for the eigenvalue analysis".into(),
        ));
    }
    let p = p.min(n).max(1);
    let q = (2 * p).max(p + 8).min(n);
    let registry = SolverRegistry::default();
    let mut solver = registry
        .create_selected(k, selection)
        .map_err(FemError::from)?;
    solver.factor(k)?;

    // Starting vectors (Bathe): diag(B), unit vectors at max |B_ii|/K_ii.
    let bd: Vec<f64> = (0..n).map(|i| b.get(i, i).abs()).collect();
    let kd: Vec<f64> = (0..n).map(|i| k.get(i, i).abs().max(1e-300)).collect();
    let mut x: Vec<Vec<f64>> = Vec::with_capacity(q);
    if bd.iter().any(|v| *v > 0.0) {
        x.push(bd.clone());
    } else {
        x.push(vec![1.0; n]);
    }
    let mut ratio: Vec<(usize, f64)> = (0..n).map(|i| (i, bd[i] / kd[i])).collect();
    ratio.sort_by(|a, c| c.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
    for &(i, r) in ratio.iter().take(q.saturating_sub(2)) {
        if r <= 0.0 {
            break;
        }
        let mut e = vec![0.0; n];
        e[i] = 1.0;
        x.push(e);
    }
    let mut seed = 1u64;
    while x.len() < q {
        x.push(pseudo_random(n, seed));
        seed += 1;
    }

    let mut prev: Vec<f64> = Vec::new();
    let mut mu: Vec<f64> = Vec::new();
    let mut converged = false;
    let mut iterations = 0;
    for it in 1..=opts.max_iterations {
        iterations = it;
        let y: Vec<Vec<f64>> = x.iter().map(|xi| b.matvec(xi)).collect();
        let xb = solver.solve_many(&y)?;
        let m = xb.len();
        let mut kr = vec![vec![0.0; m]; m];
        let mut br = vec![vec![0.0; m]; m];
        let bxb: Vec<Vec<f64>> = xb.iter().map(|v| b.matvec(v)).collect();
        for i in 0..m {
            for j in i..m {
                let kv = 0.5 * (dot(&xb[i], &y[j]) + dot(&xb[j], &y[i]));
                let bv = 0.5 * (dot(&xb[i], &bxb[j]) + dot(&xb[j], &bxb[i]));
                kr[i][j] = kv;
                kr[j][i] = kv;
                br[i][j] = bv;
                br[j][i] = bv;
            }
        }
        // Whitening of K_r (drop numerically dependent directions).  K_r
        // scales like μ², so it is first equilibrated by its diagonal
        // (columns nearly K-orthogonal → eigenvalues ≈ 1) before the
        // rank decision.
        let dmax = (0..m).map(|i| kr[i][i]).fold(0.0f64, f64::max);
        let dsc: Vec<f64> = (0..m)
            .map(|i| {
                if kr[i][i] > 1e-300 && kr[i][i] > 1e-40 * dmax {
                    1.0 / kr[i][i].sqrt()
                } else {
                    0.0
                }
            })
            .collect();
        let mut ks = kr;
        for i in 0..m {
            for j in 0..m {
                ks[i][j] *= dsc[i] * dsc[j];
            }
        }
        let (kl, kv) = jacobi_eig(ks);
        let kmax = kl.iter().cloned().fold(0.0f64, f64::max);
        let keep: Vec<usize> = (0..m).filter(|&i| kl[i] > 1e-10 * kmax).collect();
        let r = keep.len();
        if r == 0 {
            return Err(FemError::InvalidModel(
                "eigenvalue analysis: the mass / geometric matrix is zero".into(),
            ));
        }
        // W = D · V_keep · Λ^{-1/2}
        let w: Vec<Vec<f64>> = (0..m)
            .map(|row| {
                keep.iter()
                    .map(|&c| dsc[row] * kv[row][c] / kl[c].sqrt())
                    .collect()
            })
            .collect();
        // C = Wᵀ B_r W
        let mut c = vec![vec![0.0; r]; r];
        for a in 0..r {
            for bb in 0..r {
                let mut v = 0.0;
                for i in 0..m {
                    if w[i][a] == 0.0 {
                        continue;
                    }
                    for j in 0..m {
                        v += w[i][a] * br[i][j] * w[j][bb];
                    }
                }
                c[a][bb] = v;
            }
        }
        let (cl, cv) = jacobi_eig(c);
        let mut order: Vec<usize> = (0..r).collect();
        order.sort_by(|&a, &bb| {
            cl[bb]
                .partial_cmp(&cl[a])
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        // Q = W · Y (m × r), sorted by μ descending
        let mut newx: Vec<Vec<f64>> = Vec::with_capacity(q);
        mu = Vec::with_capacity(r);
        for &o in &order {
            mu.push(cl[o]);
            let coef: Vec<f64> = (0..m)
                .map(|i| (0..r).map(|a| w[i][a] * cv[a][o]).sum::<f64>())
                .collect();
            let mut v = vec![0.0; n];
            for (i, ci) in coef.iter().enumerate() {
                if *ci != 0.0 {
                    for (vk, xk) in v.iter_mut().zip(&xb[i]) {
                        *vk += ci * xk;
                    }
                }
            }
            newx.push(v);
        }
        let pp = p.min(mu.len());
        let mu_max = mu.iter().map(|v| v.abs()).fold(0.0, f64::max).max(1e-300);
        if prev.len() >= pp && pp > 0 {
            let ok = (0..pp).all(|i| {
                let d = (mu[i] - prev[i]).abs();
                d <= opts.tolerance * mu[i].abs().max(1e-12 * mu_max)
            });
            if ok && it > 1 {
                converged = true;
                x = newx;
                break;
            }
        }
        prev = mu.clone();
        while newx.len() < q {
            newx.push(pseudo_random(n, seed));
            seed += 1;
        }
        x = newx;
    }
    x.truncate(mu.len());
    Ok(SubspaceOut {
        mu,
        x,
        iterations,
        converged,
    })
}

// ---------------------------------------------------------------------------
// Modal analysis
// ---------------------------------------------------------------------------

/// Result of an eigenvalue (modal) analysis.
#[derive(Debug, Clone)]
pub struct ModalResult {
    /// Circular frequencies ω (rad/s), ascending.
    pub omega: Vec<f64>,
    /// Frequencies f = ω/2π (Hz).
    pub frequency: Vec<f64>,
    /// Periods T = 1/f (s).
    pub period: Vec<f64>,
    /// Mass-normalised mode shapes (global axes, 6 per node).
    pub shapes: Vec<Vec<f64>>,
    /// Participation factors Γ for `TX, TY, TZ, RX, RY, RZ`.
    pub participation: Vec<[f64; 6]>,
    /// Effective modal masses Γ² (kg / kg·m²).
    pub effective_mass: Vec<[f64; 6]>,
    /// Mobilised (free-DOF) total mass `rᵀMr` per direction.
    pub total_mass: [f64; 6],
    /// Iterations used: subspace iterations, or Lanczos block steps
    /// (applications of the shift-inverted operator to one block).
    pub iterations: usize,
    /// Whether all requested modes converged.
    pub converged: bool,
    /// Eigen solver that produced the result ([`EigenMethod::Subspace`]
    /// also when Lanczos was requested but fell back).
    pub method: EigenMethod,
    /// Lanczos thick restarts (0 for the subspace iteration).
    pub restarts: usize,
    /// Per-mode stiffness recovery of the shape (end forces of φ).
    pub mode_results: Vec<FrameAnalysisResult3D>,
    /// Node-frame shapes (internal, for the spectrum recovery).
    shapes_node: Vec<Vec<f64>>,
    /// Sturm sequence check of the computed spectrum (`None` when the
    /// factorisation could not be done, e.g. an empty free set).
    pub sturm: Option<SturmCheck>,
}

/// Result of a Sturm sequence check: the number of negative pivots of
/// `LDLᵀ(K − σM)` equals the number of eigenvalues `ω² < σ`.  With the
/// shift just above the highest computed `ω²` it must equal the number of
/// computed modes; a larger count means modes were missed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SturmCheck {
    /// Shift σ (rad²/s²).
    pub shift: f64,
    /// Negative pivots of `K − σM` = eigenvalues below σ.
    pub count: usize,
    /// Number of modes the eigen solver returned.
    pub found: usize,
    /// Re-runs triggered by a failed check before this (final) result:
    /// subspace — re-runs with a tighter tolerance; Lanczos — deflated
    /// restarts with a fresh start block.
    pub retries: usize,
    /// Eigen solver that produced the checked spectrum.
    pub method: EigenMethod,
    /// Lanczos thick restarts (all runs; 0 for the subspace iteration).
    pub restarts: usize,
}

impl SturmCheck {
    /// Modes below the highest computed one that the solver missed.
    pub fn missing(&self) -> usize {
        self.count.saturating_sub(self.found)
    }
    /// `true` when no mode below the highest computed one was missed.
    pub fn passed(&self) -> bool {
        self.count == self.found
    }
}

/// Number of negative pivots of the symmetric (possibly indefinite)
/// matrix `a` by a profile `LDLᵀ` without pivoting in reverse
/// Cuthill–McKee order (Sylvester's law of inertia).  An exactly zero
/// pivot is perturbed to a tiny positive value.
pub fn negative_pivot_count(a: &SparseMatrix) -> usize {
    let n = a.n;
    if n == 0 {
        return 0;
    }
    let (rp, cols, vals) = a.csr_data();
    // Adjacency + RCM order.
    let adj: Vec<Vec<usize>> = (0..n)
        .map(|i| {
            (rp[i]..rp[i + 1])
                .filter(|&k| cols[k] != i && vals[k] != 0.0)
                .map(|k| cols[k])
                .collect()
        })
        .collect();
    let mut order = Vec::with_capacity(n);
    let mut seen = vec![false; n];
    let mut by_degree: Vec<usize> = (0..n).collect();
    by_degree.sort_by_key(|&i| adj[i].len());
    for &start in &by_degree {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut queue = std::collections::VecDeque::from([start]);
        while let Some(v) = queue.pop_front() {
            order.push(v);
            let mut nb: Vec<usize> = adj[v].iter().copied().filter(|&w| !seen[w]).collect();
            nb.sort_by_key(|&w| adj[w].len());
            for w in nb {
                if !seen[w] {
                    seen[w] = true;
                    queue.push_back(w);
                }
            }
        }
    }
    order.reverse();
    let mut perm = vec![0usize; n]; // old -> new
    for (new, &old) in order.iter().enumerate() {
        perm[old] = new;
    }
    // Profile rows (lower triangle incl. diagonal) in the new order.
    let mut first = (0..n).collect::<Vec<usize>>();
    for i in 0..n {
        let pi = perm[i];
        for k in rp[i]..rp[i + 1] {
            let pj = perm[cols[k]];
            if pj < pi && vals[k] != 0.0 {
                first[pi] = first[pi].min(pj);
            }
        }
    }
    let mut start = vec![0usize; n + 1];
    for i in 0..n {
        start[i + 1] = start[i] + (i - first[i] + 1);
    }
    let mut prof = vec![0.0f64; start[n]];
    let mut scale = 0.0f64;
    for i in 0..n {
        let pi = perm[i];
        for k in rp[i]..rp[i + 1] {
            let pj = perm[cols[k]];
            if pj <= pi {
                prof[start[pi] + pj - first[pi]] += vals[k];
            }
            if pj == pi {
                scale = scale.max(vals[k].abs());
            }
        }
    }
    let tiny = 1e-14 * scale.max(1e-300);
    let mut d = vec![0.0f64; n];
    let mut negatives = 0usize;
    let mut w = vec![0.0f64; n]; // w_k = l_ik d_k for the current row
    for i in 0..n {
        let fi = first[i];
        let row = start[i];
        for j in fi..i {
            let fj = first[j];
            let rj = start[j];
            let lo = fi.max(fj);
            let mut s = prof[row + j - fi];
            for k in lo..j {
                s -= w[k] * prof[rj + k - fj];
            }
            // s = l_ij d_j ; store w_j = s, l_ij = s / d_j
            w[j] = s;
            prof[row + j - fi] = s / d[j];
        }
        let mut dii = prof[row + i - fi];
        for k in fi..i {
            dii -= w[k] * prof[row + k - fi];
        }
        if dii.abs() < tiny {
            dii = tiny;
        }
        if dii < 0.0 {
            negatives += 1;
        }
        d[i] = dii;
        prof[row + i - fi] = dii;
    }
    negatives
}

/// Number of eigenvalues `ω² < shift` of the model's free system
/// (Sturm sequence count of `K − shift·M`).
///
/// # Errors
///
/// Model / mass assembly errors.
pub fn sturm_count(
    solver: &FrameSolver3D,
    mass: &MassInput,
    shift: f64,
) -> Result<usize, FemError> {
    let red = solver.reduced();
    let k = red.matrix(&solver.k_global_full());
    let m = red.matrix(&solver.model.mass_matrix(mass)?);
    let mut a = SparseMatrix::new(k.n);
    for (src, f) in [(&k, 1.0), (&m, -shift)] {
        let (rp, cols, vals) = src.csr_data();
        for i in 0..src.n {
            for idx in rp[i]..rp[i + 1] {
                a.add(i, cols[idx], f * vals[idx]);
            }
        }
    }
    a.compress();
    Ok(negative_pivot_count(&a))
}

/// Sturm check of a computed spectrum: negative pivots of `K − σM` with
/// `σ = ω²_max·(1 + rel_gap)`.
pub(crate) fn sturm_check(
    k: &SparseMatrix,
    m: &SparseMatrix,
    omega_max: f64,
    found: usize,
) -> SturmCheck {
    let shift = omega_max * omega_max * (1.0 + 1e-6);
    let mut a = SparseMatrix::new(k.n);
    let (rp, cols, vals) = k.csr_data();
    for i in 0..k.n {
        for idx in rp[i]..rp[i + 1] {
            a.add(i, cols[idx], vals[idx]);
        }
    }
    let (rp, cols, vals) = m.csr_data();
    for i in 0..m.n {
        for idx in rp[i]..rp[i + 1] {
            a.add(i, cols[idx], -shift * vals[idx]);
        }
    }
    a.compress();
    SturmCheck {
        shift,
        count: negative_pivot_count(&a),
        found,
        retries: 0,
        method: EigenMethod::Subspace,
        restarts: 0,
    }
}

impl ModalResult {
    /// Effective mass ratio (0–1) of mode `i` in direction `d`.
    pub fn mass_ratio(&self, i: usize, d: usize) -> f64 {
        if self.total_mass[d] > 0.0 {
            self.effective_mass[i][d] / self.total_mass[d]
        } else {
            0.0
        }
    }

    /// Cumulative effective mass ratio of the first `i + 1` modes.
    pub fn cumulative_ratio(&self, i: usize, d: usize) -> f64 {
        (0..=i).map(|k| self.mass_ratio(k, d)).sum()
    }
}

/// Eigenvalue analysis of `model` with the given masses: the `n_modes`
/// lowest modes of `K·φ = ω²·M·φ`.
///
/// # Errors
///
/// Model / stiffness errors, a zero mass matrix, or a singular `K`.
pub fn modal_analysis(
    model: &FrameModel3D,
    mass: &MassInput,
    n_modes: usize,
    opts: EigenOptions,
) -> Result<ModalResult, FemError> {
    let solver = FrameSolver3D::from_model(model)?;
    modal_analysis_with(&solver, mass, n_modes, opts)
}

/// [`modal_analysis`] on an existing solver (its `K`, possibly `K + K_G`).
///
/// # Errors
///
/// See [`modal_analysis`].
pub fn modal_analysis_with(
    solver: &FrameSolver3D,
    mass: &MassInput,
    n_modes: usize,
    opts: EigenOptions,
) -> Result<ModalResult, FemError> {
    let model = &solver.model;
    let red = solver.reduced();
    let k = red.matrix(&solver.k_global_full());
    let m_full = model.mass_matrix(mass)?;
    let m = red.matrix(&m_full);
    let sel = &solver.solver_selection;
    let run = match opts.method {
        EigenMethod::Lanczos => match modal_lanczos(&k, &m, n_modes, opts, sel) {
            Ok(r) if r.converged => r,
            // No convergence / factorisation trouble: subspace fallback.
            lanczos => match modal_subspace(&k, &m, n_modes, opts, sel) {
                Ok(r) => r,
                Err(e) => return Err(lanczos.err().unwrap_or(e)),
            },
        },
        EigenMethod::Subspace => modal_subspace(&k, &m, n_modes, opts, sel)?,
    };
    let infl = model.influence_vectors();
    // r is a displacement pattern: restrict (not Cᵀ-sum) to free DOFs.  A
    // rigid-body field satisfies the rigid-link constraints exactly.
    let infl_r: Vec<Vec<f64>> = infl
        .iter()
        .map(|v| red.free.iter().map(|&g| v[g]).collect())
        .collect();
    let mut total = [0.0; 6];
    for d in 0..6 {
        total[d] = dot(&infl_r[d], &m.matvec(&infl_r[d]));
    }
    let mut res = ModalResult {
        omega: Vec::new(),
        frequency: Vec::new(),
        period: Vec::new(),
        shapes: Vec::new(),
        participation: Vec::new(),
        effective_mass: Vec::new(),
        total_mass: total,
        iterations: run.iterations,
        converged: run.converged,
        method: run.method,
        restarts: run.restarts,
        mode_results: Vec::new(),
        shapes_node: Vec::new(),
        sturm: None,
    };
    for (lambda, phi) in run.lambda.iter().zip(&run.vectors) {
        if res.omega.len() >= n_modes {
            break;
        }
        // Rigid-body modes (σ < 0) may come out at −ε.
        let omega = lambda.max(0.0).sqrt();
        let phi = phi.clone();
        let mphi = m.matvec(&phi);
        let mut gam = [0.0; 6];
        let mut eff = [0.0; 6];
        for d in 0..6 {
            gam[d] = dot(&mphi, &infl_r[d]);
            eff[d] = gam[d] * gam[d];
        }
        let node = red.expand(&phi);
        // Sign convention: largest translation positive.
        let mut big = 0.0f64;
        for (i, v) in node.iter().enumerate() {
            if i % 6 < 3 && v.abs() > big.abs() {
                big = *v;
            }
        }
        let sgn = if big < 0.0 { -1.0 } else { 1.0 };
        let node: Vec<f64> = node.iter().map(|v| v * sgn).collect();
        for g in gam.iter_mut() {
            *g *= sgn;
        }
        let rec = solver.recover(node.clone(), false)?;
        res.omega.push(omega);
        res.frequency.push(omega / (2.0 * std::f64::consts::PI));
        res.period.push(2.0 * std::f64::consts::PI / omega);
        res.shapes.push(rec.displacements.clone());
        res.participation.push(gam);
        res.effective_mass.push(eff);
        res.mode_results.push(rec);
        res.shapes_node.push(node);
    }
    if res.omega.is_empty() {
        return Err(FemError::InvalidModel(
            "eigenvalue analysis found no mode: define masses (self weight, nodal masses or loads to masses) on free DOFs".into(),
        ));
    }
    let omega_max = res.omega.iter().cloned().fold(0.0f64, f64::max);
    let mut st = match run.sturm {
        Some(s) if s.found == res.omega.len() => s,
        _ => sturm_check(&k, &m, omega_max, res.omega.len()),
    };
    st.retries = run.retries;
    st.method = run.method;
    st.restarts = run.restarts;
    res.sturm = Some(st);
    Ok(res)
}

/// Subspace iteration with Sturm-triggered tighter re-runs.
fn modal_subspace(
    k: &SparseMatrix,
    m: &SparseMatrix,
    n_modes: usize,
    opts: EigenOptions,
    sel: &SolverSelection,
) -> Result<EigenRun, FemError> {
    // Subspace iteration can stop on stagnated Ritz values before a mode
    // that lies between them has emerged (seen on a 3-span girder: 7
    // modes below the 6th computed one were missed at tol 1e-8).  The
    // Sturm sequence count detects this; retry with a tighter tolerance.
    let mut out = subspace_iteration(k, m, n_modes, opts, sel)?;
    let mut retries = 0usize;
    loop {
        let found: Vec<f64> = out.mu.iter().copied().filter(|v| *v > 0.0).collect();
        let n_found = found.len().min(n_modes);
        if n_found == 0 || retries >= 3 {
            break;
        }
        let mu_min = found[..n_found]
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min);
        let w2 = 1.0 / mu_min;
        let st = sturm_check(k, m, w2.sqrt(), n_found);
        if st.passed() {
            break;
        }
        retries += 1;
        let o = EigenOptions {
            tolerance: (opts.tolerance * 1e-3f64.powi(retries as i32)).max(1e-15),
            max_iterations: opts.max_iterations * (1 + retries),
            ..opts
        };
        out = subspace_iteration(k, m, n_modes, o, sel)?;
    }
    let mu_max = out.mu.iter().cloned().fold(0.0f64, f64::max);
    let mut run = EigenRun {
        lambda: Vec::new(),
        vectors: Vec::new(),
        iterations: out.iterations,
        restarts: 0,
        retries,
        converged: out.converged,
        method: EigenMethod::Subspace,
        sturm: None,
    };
    for (mu, x) in out.mu.iter().zip(&out.x) {
        if *mu <= 1e-14 * mu_max.max(1e-300) {
            break; // massless directions (infinite frequency)
        }
        let scale = 1.0 / mu.sqrt(); // xᵀMx = μ → φ = x/√μ
        run.lambda.push(1.0 / mu);
        run.vectors.push(x.iter().map(|v| v * scale).collect());
    }
    Ok(run)
}

/// Factorise `K − σM`.  Automatic shift: σ = 0, else (singular `K`)
/// σ = −10⁻⁶·s, −10⁻⁴·s, −10⁻²·s with `s = ΣK_ii / ΣM_ii`.
fn factor_shifted(
    k: &SparseMatrix,
    m: &SparseMatrix,
    shift: Option<f64>,
    sel: &SolverSelection,
) -> Result<(f64, SparseMatrix, Box<dyn LinearSolver>), FemError> {
    let registry = SolverRegistry::default();
    let factor = |sigma: f64| -> Result<(SparseMatrix, Box<dyn LinearSolver>), FemError> {
        let a = add_scaled(k, m, -sigma);
        let mut s = registry.create_selected(&a, sel).map_err(FemError::from)?;
        s.factor(&a)?;
        Ok((a, s))
    };
    if let Some(sigma) = shift {
        if !sigma.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "eigen shift must be finite, got {sigma}"
            )));
        }
        let (a, s) = factor(sigma)?;
        if sigma > 0.0 && negative_pivot_count(&a) > 0 {
            return Err(FemError::InvalidInput(format!(
                "eigen shift {sigma} lies above the lowest eigenvalue (K − σM is indefinite)"
            )));
        }
        return Ok((sigma, a, s));
    }
    let first = match factor(0.0) {
        Ok((a, s)) => return Ok((0.0, a, s)),
        Err(e) => e,
    };
    let kd: f64 = (0..k.n).map(|i| k.get(i, i).abs()).sum();
    let md: f64 = (0..m.n).map(|i| m.get(i, i).abs()).sum();
    if md.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return Err(first);
    }
    let scale = kd / md;
    for f in [1e-6, 1e-4, 1e-2] {
        if let Ok((a, s)) = factor(-f * scale) {
            return Ok((-f * scale, a, s));
        }
    }
    Err(first)
}

/// Shift-invert block Lanczos with the Sturm completeness loop.
fn modal_lanczos(
    k: &SparseMatrix,
    m: &SparseMatrix,
    n_modes: usize,
    opts: EigenOptions,
    sel: &SolverSelection,
) -> Result<EigenRun, FemError> {
    if k.n == 0 {
        return Err(FemError::InvalidModel(
            "no free degrees of freedom for the eigenvalue analysis".into(),
        ));
    }
    let (_sigma, a, solver) = factor_shifted(k, m, opts.shift, sel)?;
    let mut params = LanczosParams {
        nev: n_modes.max(1),
        block: LANCZOS_BLOCK,
        tol: opts.tolerance,
        max_restarts: opts.max_iterations.max(1),
        seed: 1,
        wanted: Wanted::Largest,
    };
    let mut run = EigenRun {
        lambda: Vec::new(),
        vectors: Vec::new(),
        iterations: 0,
        restarts: 0,
        retries: 0,
        converged: true,
        method: EigenMethod::Lanczos,
        sturm: None,
    };
    let mut pairs: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut start: Vec<Vec<f64>> = Vec::new();
    loop {
        let out = block_lanczos(&a, m, solver.as_ref(), &start, &params)?;
        run.iterations += out.steps;
        run.restarts += out.restarts;
        if !out.converged {
            run.converged = false;
            return Ok(run);
        }
        let mu_ref = out.mu.iter().cloned().fold(0.0f64, f64::max);
        pairs.clear();
        start = out.x.clone();
        for (mu, x) in out.mu.iter().zip(out.x) {
            if *mu <= 1e-14 * mu_ref.max(1e-300) {
                continue; // massless directions (infinite frequency)
            }
            let kx = dot(&x, &k.matvec(&x));
            let mx = dot(&x, &m.matvec(&x));
            if mx.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                continue;
            }
            let s = 1.0 / mx.sqrt();
            pairs.push((kx / mx, x.iter().map(|v| v * s).collect()));
        }
        pairs.sort_by(|p, q| p.0.partial_cmp(&q.0).unwrap_or(std::cmp::Ordering::Equal));
        pairs.truncate(n_modes);
        if pairs.is_empty() || run.retries >= MAX_STURM_ROUNDS {
            break;
        }
        let lmax = pairs.last().map(|p| p.0).unwrap_or(0.0);
        let st = sturm_check(k, m, lmax.max(0.0).sqrt(), pairs.len());
        run.sturm = Some(st);
        if st.count <= pairs.len() || out.mu.is_empty() || params.nev >= k.n {
            break;
        }
        // Missed modes below the highest one: re-run for `count` modes,
        // starting from the vectors found plus a fresh random block.
        run.retries += 1;
        params.nev = st.count.max(params.nev + 1);
        params.seed = 1 + 7919 * run.retries as u64;
    }
    for (l, v) in pairs {
        run.lambda.push(l);
        run.vectors.push(v);
    }
    Ok(run)
}

impl FrameSolver3D {
    /// The assembled, constraint-reduced stiffness (n_dof × n_dof).
    pub(super) fn k_global_full(&self) -> SparseMatrix {
        self.k_global.clone()
    }
}

// ---------------------------------------------------------------------------
// Buckling
// ---------------------------------------------------------------------------

/// Result of a linear buckling analysis.
#[derive(Debug, Clone)]
pub struct BucklingResult {
    /// Critical load factors λ (ascending |λ|; negative = load reversal).
    pub factors: Vec<f64>,
    /// Mode shapes, global axes, max |translation| = 1.
    pub shapes: Vec<Vec<f64>>,
    /// Per-mode result snapshots (displacements = shape).
    pub mode_results: Vec<FrameAnalysisResult3D>,
    /// Iterations used (subspace iterations / Lanczos block steps).
    pub iterations: usize,
    /// Whether the iteration converged.
    pub converged: bool,
    /// Eigen solver that produced the result.
    pub method: EigenMethod,
    /// Sturm check of the returned factors: negative pivots of `K − Λ·B`
    /// (plus `K + Λ·B` when both signs are requested), `B = −K_G`,
    /// `Λ = max|λ|·(1 + 10⁻⁶)` = factors with `|λ| < Λ`.  `shift` is `Λ`
    /// (a load factor, not ω²).  `None` for the subspace iteration.
    pub sturm: Option<SturmCheck>,
}

/// Member axial force (tension +) of every member of a static result: the
/// mean of the two end values `(f_j,x − f_i,x)/2`.
pub fn member_axial_forces(result: &FrameAnalysisResult3D) -> Vec<f64> {
    result
        .member_end_forces
        .iter()
        .map(|f| 0.5 * (f[6] - f[0]))
        .collect()
}

/// Linear buckling: `(K + K_G(N_const) + λ·K_G(N_var))·φ = 0`.
///
/// `axial_var` are the member axial forces of the reference (variable)
/// load, `axial_const` optional constant (unfactored) axial forces.  With
/// `positive_only` only λ > 0 are returned.
///
/// # Errors
///
/// Model errors, `K + K_G(const)` not positive definite, or no buckling
/// mode (no compression).
pub fn buckling_analysis(
    model: &FrameModel3D,
    axial_var: &[f64],
    axial_const: Option<&[f64]>,
    n_modes: usize,
    positive_only: bool,
    opts: EigenOptions,
) -> Result<BucklingResult, FemError> {
    let solver = FrameSolver3D::from_model_with_axial(model, axial_const)?;
    let red = solver.reduced();
    let k = red.matrix(&solver.k_global_full());
    let kg_full = model.geometric_stiffness(axial_var)?;
    let kg = red.matrix(&kg_full);
    let mut neg = SparseMatrix::new(kg.n);
    {
        let (rp, cols, vals) = kg.csr_data();
        for i in 0..kg.n {
            for idx in rp[i]..rp[i + 1] {
                neg.add(i, cols[idx], -vals[idx]);
            }
        }
    }
    neg.compress();
    let sel = solver.solver_selection.clone();
    let mut method = opts.method;
    let mut sturm = None;
    let mut lanczos_run = None;
    if method == EigenMethod::Lanczos {
        match buckling_lanczos(&k, &neg, n_modes, positive_only, opts, &sel) {
            Ok(r) if r.0.converged => lanczos_run = Some(r),
            Ok(_) => method = EigenMethod::Subspace,
            Err(e) => {
                // K not positive definite etc.: the subspace iteration
                // would fail on the same factorisation.
                if matches!(e, FemError::SolverError { .. }) {
                    return Err(e);
                }
                method = EigenMethod::Subspace;
            }
        }
    }
    let mut pairs: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut iterations = 0;
    let mut converged = true;
    if let Some((run, st)) = lanczos_run {
        iterations = run.iterations;
        sturm = Some(st);
        pairs = run.lambda.into_iter().zip(run.vectors).collect();
    } else {
        let mut run = |b: &SparseMatrix, sign: f64| -> Result<(), FemError> {
            let out = subspace_iteration(&k, b, n_modes, opts, &sel)?;
            iterations = iterations.max(out.iterations);
            converged &= out.converged;
            let mu_max = out.mu.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
            for (mu, x) in out.mu.into_iter().zip(out.x) {
                if mu > 1e-12 * mu_max.max(1e-300) {
                    pairs.push((sign / mu, x));
                }
            }
            Ok(())
        };
        run(&neg, 1.0)?;
        if !positive_only {
            run(&kg, -1.0)?;
        }
    }
    pairs.sort_by(|a, b| {
        a.0.abs()
            .partial_cmp(&b.0.abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    pairs.truncate(n_modes);
    if pairs.is_empty() {
        return Err(FemError::InvalidModel(
            "buckling analysis found no mode: the reference load produces no compression".into(),
        ));
    }
    let mut res = BucklingResult {
        factors: Vec::new(),
        shapes: Vec::new(),
        mode_results: Vec::new(),
        iterations,
        converged,
        method,
        sturm,
    };
    for (lambda, x) in pairs {
        let node = red.expand(&x);
        let mut big = 0.0f64;
        for (i, v) in node.iter().enumerate() {
            if i % 6 < 3 && v.abs() > big.abs() {
                big = *v;
            }
        }
        if big == 0.0 {
            big = node
                .iter()
                .cloned()
                .fold(0.0f64, |a, v| if v.abs() > a.abs() { v } else { a });
        }
        let s = if big != 0.0 { 1.0 / big } else { 1.0 };
        let node: Vec<f64> = node.iter().map(|v| v * s).collect();
        let rec = solver.recover(node, false)?;
        res.factors.push(lambda);
        res.shapes.push(rec.displacements.clone());
        res.mode_results.push(rec);
    }
    Ok(res)
}

/// Sturm count of buckling factors: eigenvalues of `K·φ = λ·B·φ` with
/// `0 < λ < Λ` (plus `−Λ < λ < 0` when `both`).
fn buckling_sturm(k: &SparseMatrix, b: &SparseMatrix, big: f64, both: bool) -> usize {
    let mut c = negative_pivot_count(&add_scaled(k, b, -big));
    if both {
        c += negative_pivot_count(&add_scaled(k, b, big));
    }
    c
}

/// Shift-invert (σ = 0) block Lanczos for `K·φ = λ·B·φ`, `B = −K_G`, in
/// the `K`-inner product (`B` indefinite), with the Sturm completeness loop.
fn buckling_lanczos(
    k: &SparseMatrix,
    b: &SparseMatrix,
    n_modes: usize,
    positive_only: bool,
    opts: EigenOptions,
    sel: &SolverSelection,
) -> Result<(EigenRun, SturmCheck), FemError> {
    if k.n == 0 {
        return Err(FemError::InvalidModel(
            "no free degrees of freedom for the buckling analysis".into(),
        ));
    }
    let registry = SolverRegistry::default();
    let mut solver = registry.create_selected(k, sel).map_err(FemError::from)?;
    solver.factor(k)?;
    let mut params = LanczosParams {
        nev: n_modes.max(1),
        block: LANCZOS_BLOCK,
        tol: opts.tolerance,
        max_restarts: opts.max_iterations.max(1),
        seed: 1,
        wanted: if positive_only {
            Wanted::Largest
        } else {
            Wanted::LargestAbs
        },
    };
    let mut run = EigenRun {
        lambda: Vec::new(),
        vectors: Vec::new(),
        iterations: 0,
        restarts: 0,
        retries: 0,
        converged: true,
        method: EigenMethod::Lanczos,
        sturm: None,
    };
    let mut pairs: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut start: Vec<Vec<f64>> = Vec::new();
    let mut st = SturmCheck {
        shift: 0.0,
        count: 0,
        found: 0,
        retries: 0,
        method: EigenMethod::Lanczos,
        restarts: 0,
    };
    loop {
        let out = block_lanczos(k, b, solver.as_ref(), &start, &params)?;
        run.iterations += out.steps;
        run.restarts += out.restarts;
        if !out.converged {
            run.converged = false;
            return Ok((run, st));
        }
        let mu_ref = out.mu.iter().map(|v| v.abs()).fold(0.0f64, f64::max);
        pairs.clear();
        start = out.x.clone();
        for (mu, x) in out.mu.iter().zip(out.x) {
            let keep = if positive_only {
                *mu > 1e-12 * mu_ref.max(1e-300)
            } else {
                mu.abs() > 1e-12 * mu_ref.max(1e-300)
            };
            if keep {
                let lam = dot(&x, &k.matvec(&x)) / dot(&x, &b.matvec(&x));
                pairs.push((lam, x));
            }
        }
        pairs.sort_by(|p, q| {
            p.0.abs()
                .partial_cmp(&q.0.abs())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        pairs.truncate(n_modes);
        if pairs.is_empty() {
            break;
        }
        let big = pairs.iter().map(|p| p.0.abs()).fold(0.0f64, f64::max) * (1.0 + 1e-6);
        st.shift = big;
        st.count = buckling_sturm(k, b, big, !positive_only);
        st.found = pairs.len();
        if st.count <= pairs.len()
            || out.mu.is_empty()
            || run.retries >= MAX_STURM_ROUNDS
            || params.nev >= k.n
        {
            break;
        }
        run.retries += 1;
        params.nev = (params.nev + st.count - pairs.len()).max(params.nev + 1);
        params.seed = 1 + 7919 * run.retries as u64;
    }
    st.retries = run.retries;
    st.restarts = run.restarts;
    for (l, v) in pairs {
        run.lambda.push(l);
        run.vectors.push(v);
    }
    Ok((run, st))
}

// ---------------------------------------------------------------------------
// P-Δ
// ---------------------------------------------------------------------------

/// Outcome of a P-Δ iteration.
#[derive(Debug, Clone)]
pub struct PDeltaOutcome {
    /// Converged member axial forces of the P-Δ combination (tension +).
    pub axial: Vec<f64>,
    /// Iterations performed.
    pub iterations: usize,
    /// Whether the displacement norm converged within the tolerance.
    pub converged: bool,
    /// Relative displacement change per iteration.
    pub history: Vec<f64>,
}

/// P-Δ fixed-point iteration for a combination `Σ factor·case` (all case
/// models share the topology): `N ← N(Σ f·u(K + K_G(N)))` until
/// `‖Δu‖ ≤ tol·‖u‖`.
///
/// # Errors
///
/// Model / solve errors; a P-Δ operator that is no longer positive
/// definite (load above the critical load) surfaces as a solver error.
pub fn p_delta_iterate(
    cases: &[(&FrameModel3D, f64)],
    max_iterations: usize,
    tolerance: f64,
) -> Result<PDeltaOutcome, FemError> {
    let Some((first, _)) = cases.first() else {
        return Err(FemError::InvalidInput(
            "P-Δ combination has no load case".into(),
        ));
    };
    let n_mem = first.members.len();
    let mut axial = vec![0.0; n_mem];
    let mut prev_u: Option<Vec<f64>> = None;
    let mut history = Vec::new();
    let mut converged = false;
    let mut iterations = 0;
    for it in 0..max_iterations.max(1) + 1 {
        let ax = if it == 0 {
            None
        } else {
            Some(axial.as_slice())
        };
        let mut u: Vec<f64> = Vec::new();
        let mut n_new = vec![0.0; n_mem];
        for (model, f) in cases {
            if model.members.len() != n_mem {
                return Err(FemError::InvalidInput(
                    "P-Δ load cases do not share the model topology".into(),
                ));
            }
            let r = FrameSolver3D::from_model_with_axial(model, ax)?.solve()?;
            if u.is_empty() {
                u = vec![0.0; r.displacements.len()];
            }
            for (a, b) in u.iter_mut().zip(&r.displacements) {
                *a += f * b;
            }
            for (a, b) in n_new.iter_mut().zip(member_axial_forces(&r)) {
                *a += f * b;
            }
        }
        if let Some(p) = &prev_u {
            iterations = it;
            let du: f64 = u
                .iter()
                .zip(p)
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                .sqrt();
            let nu: f64 = u.iter().map(|a| a * a).sum::<f64>().sqrt();
            let rel = if nu > 0.0 { du / nu } else { 0.0 };
            history.push(rel);
            if rel <= tolerance {
                converged = true;
                axial = n_new;
                break;
            }
        }
        prev_u = Some(u);
        axial = n_new;
        if it >= max_iterations {
            break;
        }
    }
    Ok(PDeltaOutcome {
        axial,
        iterations,
        converged,
        history,
    })
}

// ---------------------------------------------------------------------------
// Response spectrum
// ---------------------------------------------------------------------------

/// Modal combination rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ModalCombination {
    /// Square root of the sum of squares.
    Srss,
    /// Complete quadratic combination (Der Kiureghian).
    #[default]
    Cqc,
}

/// CQC correlation coefficient ρ_ij (Der Kiureghian, 1981).
pub fn cqc_coefficient(wi: f64, wj: f64, zi: f64, zj: f64) -> f64 {
    let r = wj / wi;
    let num = 8.0 * (zi * zj).sqrt() * (zi + r * zj) * r.powf(1.5);
    let den = (1.0 - r * r).powi(2)
        + 4.0 * zi * zj * r * (1.0 + r * r)
        + 4.0 * (zi * zi + zj * zj) * r * r;
    if den <= 0.0 { 1.0 } else { num / den }
}

/// Combine per-mode values `v[i]` by SRSS or CQC.
pub fn combine_modal_values(v: &[f64], omega: &[f64], damping: f64, rule: ModalCombination) -> f64 {
    match rule {
        ModalCombination::Srss => v.iter().map(|x| x * x).sum::<f64>().sqrt(),
        ModalCombination::Cqc => {
            let mut s = 0.0;
            for i in 0..v.len() {
                for j in 0..v.len() {
                    let rho = if i == j {
                        1.0
                    } else {
                        cqc_coefficient(omega[i], omega[j], damping, damping)
                    };
                    s += v[i] * rho * v[j];
                }
            }
            s.max(0.0).sqrt()
        }
    }
}

/// Response spectrum analysis.
///
/// `sa[i]` is the spectral acceleration (m/s², already scaled) of mode `i`;
/// `dir` the global unit excitation direction.  Returns the combined
/// (absolute) result and the per-mode responses.
///
/// # Errors
///
/// `sa` shorter than the mode count, or recovery errors.
pub fn response_spectrum(
    solver: &FrameSolver3D,
    modal: &ModalResult,
    sa: &[f64],
    dir: [f64; 3],
    damping: f64,
    rule: ModalCombination,
) -> Result<(FrameAnalysisResult3D, Vec<FrameAnalysisResult3D>), FemError> {
    let nm = modal.omega.len();
    if sa.len() < nm {
        return Err(FemError::InvalidInput(format!(
            "spectrum values for {} of {nm} modes",
            sa.len()
        )));
    }
    let mut per_mode = Vec::with_capacity(nm);
    for i in 0..nm {
        let g: f64 = (0..3).map(|d| dir[d] * modal.participation[i][d]).sum();
        let w2 = modal.omega[i] * modal.omega[i];
        let s = g * sa[i] / w2;
        let u: Vec<f64> = modal.shapes_node[i].iter().map(|v| v * s).collect();
        per_mode.push(solver.recover(u, false)?);
    }
    let first = per_mode
        .first()
        .cloned()
        .ok_or_else(|| FemError::InvalidInput("response spectrum: no modes".into()))?;
    let mut out = first;
    // Modal combination (SRSS/CQC/ABS) is not an equilibrium state.
    out.applied_resultant = None;
    let omega = &modal.omega;
    let mut buf = vec![0.0; nm];
    let mut fold = |get: &dyn Fn(&FrameAnalysisResult3D) -> f64| {
        for (b, r) in buf.iter_mut().zip(&per_mode) {
            *b = get(r);
        }
        combine_modal_values(&buf, omega, damping, rule)
    };
    for i in 0..out.displacements.len() {
        out.displacements[i] = fold(&|r| r.displacements[i]);
    }
    for i in 0..out.reactions.len() {
        out.reactions[i] = fold(&|r| r.reactions[i]);
    }
    for m in 0..out.member_end_forces.len() {
        for k in 0..12 {
            out.member_end_forces[m][k] = fold(&|r| r.member_end_forces[m][k]);
        }
    }
    Ok((out, per_mode))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jacobi_matches_2x2() {
        let (l, v) = jacobi_eig(vec![vec![2.0, 1.0], vec![1.0, 2.0]]);
        let mut l2 = l.clone();
        l2.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((l2[0] - 1.0).abs() < 1e-12 && (l2[1] - 3.0).abs() < 1e-12);
        let d = v[0][0] * v[0][1] + v[1][0] * v[1][1];
        assert!(d.abs() < 1e-12);
    }

    #[test]
    fn cqc_limits() {
        assert!((cqc_coefficient(10.0, 10.0, 0.05, 0.05) - 1.0).abs() < 1e-12);
        // Equal-damping closed form 8ζ²(1+r)r^1.5/((1−r²)²+4ζ²r(1+r)²)
        let (z, r) = (0.05, 0.9_f64);
        let expect = 8.0 * z * z * (1.0 + r) * r.powf(1.5)
            / ((1.0 - r * r).powi(2) + 4.0 * z * z * r * (1.0 + r).powi(2));
        assert!((cqc_coefficient(1.0, r, z, z) - expect).abs() < 1e-12);
    }
}
