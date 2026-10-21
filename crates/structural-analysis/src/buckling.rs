//! Linear (**eigenvalue**) buckling analysis for 3-D frames.
//!
//! Given a *reference* load case, the solver first runs a static analysis to
//! obtain the member axial forces, assembles the elastic stiffness `K` and the
//! geometric stiffness `K_g`, and solves the generalised eigenproblem
//!
//! ```text
//! K φ = λ · (−K_g) φ
//! ```
//!
//! for the smallest positive eigenvalues `λ`.  Each `λ` is a **critical load
//! factor**: the reference load scaled by `λ` makes the structure buckle, so
//! the critical axial load is `λ · N_ref` and the critical applied load is
//! `λ · P_ref`.
//!
//! ## Geometric stiffness
//!
//! `K_g` is the consistent geometric stiffness of a 3-D beam element carrying
//! an axial force `N` (tension positive, so tension *stiffens*):
//!
//! ```text
//! K_t = K_e + K_g ,   K_g,ab = N · ∫ (dN_a/dx)(dN_b/dx) dx
//! ```
//!
//! evaluated with the Hermite cubic transverse shape functions of the element,
//! in the element's own local axes, then rotated to global coordinates with the
//! same `Tᵀ K T` transform used for the elastic stiffness.
//!
//! ## Scope
//!
//! Linear (geometric-stiffness) buckling of the 3-D frame element library under
//! proportional loading.  Member axial forces are recovered from the reference
//! static solution (equal to `EA/L · Δu` for members without axial member
//! loads); member end releases are **not** condensed out of `K_g` (they affect
//! `K_e` only).  No material or geometric nonlinearity beyond the geometric
//! stiffness, and no lateral-torsional coupling beyond what the element itself
//! provides.

use crate::beam_fem::FemError;
use crate::frame3d::FrameModel3D;
use crate::modal::jacobi_eigen;
use section_properties::fea::SparseMatrix;

/// Result of a linear buckling analysis.
#[derive(Debug, Clone)]
pub struct BucklingResult3D {
    /// Critical load factors `λ_cr`, ascending.  The critical reference load
    /// multiplier is `load_factors[0]`.
    pub load_factors: Vec<f64>,
    /// Buckling mode shapes, one per factor; each is a full DOF vector
    /// (`6·node + dof`) normalised so its largest absolute component is `1`.
    pub mode_shapes: Vec<Vec<f64>>,
    /// Total number of DOF in the model.
    pub n_dof: usize,
    /// Reference axial force per member (tension positive) from the reference
    /// static solution, ordered by member index.
    pub axial_forces: Vec<f64>,
}

impl BucklingResult3D {
    /// Number of computed buckling factors.
    pub fn len(&self) -> usize {
        self.load_factors.len()
    }

    /// Whether no factors were computed (never the case on success —
    /// `n_modes ≥ 1`).
    pub fn is_empty(&self) -> bool {
        self.load_factors.is_empty()
    }

    /// Critical load factor of mode `i`, or `None` if out of range.
    pub fn load_factor(&self, i: usize) -> Option<f64> {
        self.load_factors.get(i).copied()
    }

    /// The first (lowest) critical load factor, or `None` if none were found.
    pub fn critical_load_factor(&self) -> Option<f64> {
        self.load_factors.first().copied()
    }

    /// Buckling mode shape `i` (full DOF vector), or `None` if out of range.
    pub fn mode_shape(&self, i: usize) -> Option<&[f64]> {
        self.mode_shapes.get(i).map(Vec::as_slice)
    }

    /// Displacement component `dof` of `node` in mode `i`, or `None` if out of
    /// range.
    pub fn mode_displacement(&self, i: usize, node: usize, dof: usize) -> Option<f64> {
        let shape = self.mode_shapes.get(i)?;
        shape.get(node * 6 + dof).copied()
    }
}

/// Solve the linear buckling eigenproblem for `model`, returning the lowest
/// `n_modes` critical load factors and buckling mode shapes.
///
/// The model's configured loads are the **reference load case**; every factor
/// scales that whole case.  See the [module docs](self) for the formulation.
///
/// # Errors
///
/// [`FemError::InvalidModel`] for an empty model, a model containing shell
/// elements (shells contribute no geometric stiffness), a singular (unstable)
/// or fully restrained stiffness, or a reference load state with no
/// compressive force (so no positive buckling factor exists); [`FemError::InvalidInput`]
/// if `n_modes` is zero.  Errors from the reference static solve are propagated.
pub fn solve_buckling(model: &FrameModel3D, n_modes: usize) -> Result<BucklingResult3D, FemError> {
    if n_modes == 0 {
        return Err(FemError::InvalidInput(
            "n_modes must be at least 1".to_string(),
        ));
    }
    if model.n_nodes() == 0 {
        return Err(FemError::InvalidModel("model has no nodes".to_string()));
    }
    if model.n_shells() > 0 {
        return Err(FemError::InvalidModel(format!(
            "buckling analysis does not support shell elements, but the model has {} shell(s): \
             shells contribute no geometric stiffness, so the eigenproblem would \
             ignore their plate-buckling modes and report a wrong critical factor",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(FemError::InvalidModel(format!(
            "buckling analysis does not support solid elements, but the model has {} solid(s): \
             solids contribute no geometric stiffness, so the eigenproblem would \
             ignore their buckling modes and report a wrong critical factor",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(FemError::InvalidModel("model has no members".to_string()));
    }

    // Reference static solution: supplies the member axial forces.
    let reference = model.solve()?;

    let n = model.n_dof();
    let mut k = SparseMatrix::new(n);
    let mut kg = SparseMatrix::new(n);
    let mut axial = vec![0.0_f64; model.n_members()];

    for mi in 0..model.n_members() {
        let m = model.member(mi).expect("member index in range");
        let ni = m.node_i();
        let nj = m.node_j();
        let pi = model.node(ni).expect("node index in range").coords();
        let pj = model.node(nj).expect("node index in range").coords();
        let map = [
            model.dof_index(ni, 0),
            model.dof_index(ni, 1),
            model.dof_index(ni, 2),
            model.dof_index(ni, 3),
            model.dof_index(ni, 4),
            model.dof_index(ni, 5),
            model.dof_index(nj, 0),
            model.dof_index(nj, 1),
            model.dof_index(nj, 2),
            model.dof_index(nj, 3),
            model.dof_index(nj, 4),
            model.dof_index(nj, 5),
        ];

        // Elastic stiffness.
        let ke = m.global_stiffness(pi, pj)?;
        for a in 0..12 {
            for b in 0..12 {
                if ke[a][b] != 0.0 {
                    k.add(map[a], map[b], ke[a][b]);
                }
            }
        }

        // Reference axial force: local end force at DOF 0 is `−N` (tension
        // positive), matching `f_local = K_local·u_local − f_eq` recovery.
        let nax = -reference.member_end_forces(mi)?[0];
        axial[mi] = nax;
        if nax == 0.0 {
            continue;
        }

        let l = m.length(pi, pj);
        let kg_local = geometric_stiffness_local(nax, l);
        let t = m.transformation_matrix(pi, pj)?;

        // K_g_global = Tᵀ · K_g_local · T
        for i in 0..12 {
            for j in 0..12 {
                let mut s = 0.0;
                for kk in 0..12 {
                    for ll in 0..12 {
                        s += t[kk][i] * kg_local[kk][ll] * t[ll][j];
                    }
                }
                if s != 0.0 {
                    kg.add(map[i], map[j], s);
                }
            }
        }
    }
    k.compress();
    kg.compress();

    // --- Reduce to free DOFs. ----------------------------------------------
    let fixed = model.restrained_dof_mask();
    let mut free_global: Vec<usize> = Vec::new();
    let mut free_of_global = vec![-1_i64; n];
    for g in 0..n {
        if !fixed[g] {
            free_of_global[g] = free_global.len() as i64;
            free_global.push(g);
        }
    }
    let nf = free_global.len();
    if nf == 0 {
        return Err(FemError::InvalidModel(
            "model has no free DOF (fully restrained)".to_string(),
        ));
    }

    let k_row = k.row_ptr();
    let k_col = k.csr_cols();
    let k_val = k.csr_vals();
    let g_row = kg.row_ptr();
    let g_col = kg.csr_cols();
    let g_val = kg.csr_vals();

    let mut k_ff = vec![0.0_f64; nf * nf];
    for (fi, &gi) in free_global.iter().enumerate() {
        for idx in k_row[gi]..k_row[gi + 1] {
            let fj = free_of_global[k_col[idx]];
            if fj >= 0 {
                k_ff[fi * nf + fj as usize] += k_val[idx];
            }
        }
    }
    let mut kg_ff = vec![0.0_f64; nf * nf];
    for (fi, &gi) in free_global.iter().enumerate() {
        for idx in g_row[gi]..g_row[gi + 1] {
            let fj = free_of_global[g_col[idx]];
            if fj >= 0 {
                kg_ff[fi * nf + fj as usize] += g_val[idx];
            }
        }
    }

    // Symmetrise (guards against round-off) and form B = −K_g, so that a
    // compressive reference state (N < 0) makes B positive semi-definite and
    // the wanted factors λ = 1/μ are positive.
    let mut b = vec![0.0_f64; nf * nf];
    for i in 0..nf {
        for j in 0..nf {
            let kavg = 0.5 * (k_ff[i * nf + j] + k_ff[j * nf + i]);
            k_ff[i * nf + j] = kavg;
            k_ff[j * nf + i] = kavg;
            b[i * nf + j] = -kg_ff[i * nf + j];
        }
    }

    // --- Generalised problem K φ = λ B φ via Cholesky of K. ----------------
    // Let K = L Lᵀ.  The pencil reduces to the standard symmetric problem
    // C y = μ y with C = L⁻¹ B L⁻ᵀ and μ = 1/λ, φ = L⁻ᵀ y.
    let chol = cholesky(&k_ff, nf).ok_or_else(|| {
        FemError::InvalidModel(
            "global stiffness is singular — the structure is unstable; check supports".to_string(),
        )
    })?;
    let x = forward_solve_lower(&chol, nf, &b, nf);
    let mut xt = vec![0.0_f64; nf * nf];
    for i in 0..nf {
        for j in 0..nf {
            xt[i * nf + j] = x[j * nf + i];
        }
    }
    let y = forward_solve_lower(&chol, nf, &xt, nf);
    let mut c = vec![0.0_f64; nf * nf];
    for i in 0..nf {
        for j in 0..nf {
            c[i * nf + j] = y[j * nf + i];
        }
    }
    for i in 0..nf {
        for j in 0..i {
            let avg = 0.5 * (c[i * nf + j] + c[j * nf + i]);
            c[i * nf + j] = avg;
            c[j * nf + i] = avg;
        }
    }

    let (mu, evecs) = jacobi_eigen(c, nf);

    let mu_max = mu.iter().cloned().fold(0.0_f64, |a, v| a.max(v.abs()));
    let tol = 1e-9 * mu_max;
    let mut order: Vec<usize> = (0..nf).filter(|&i| mu[i] > tol).collect();
    if order.is_empty() {
        return Err(FemError::InvalidModel(
            "no positive buckling factor: the reference load produces no compressive axial force"
                .to_string(),
        ));
    }
    // Largest μ = smallest λ.
    order.sort_by(|&p, &q| mu[q].partial_cmp(&mu[p]).unwrap());

    let take = n_modes.min(order.len());
    let mut load_factors = Vec::with_capacity(take);
    let mut mode_shapes = Vec::with_capacity(take);
    for &mode in order.iter().take(take) {
        load_factors.push(1.0 / mu[mode]);

        let ycol: Vec<f64> = (0..nf).map(|i| evecs[i * nf + mode]).collect();
        let phi_f = back_solve_lower_transpose(&chol, nf, &ycol);

        let mut shape = vec![0.0_f64; n];
        for (fi, &gi) in free_global.iter().enumerate() {
            shape[gi] = phi_f[fi];
        }
        let max_abs = shape.iter().fold(0.0_f64, |a, v| a.max(v.abs()));
        if max_abs > 0.0 {
            for v in shape.iter_mut() {
                *v /= max_abs;
            }
        }
        mode_shapes.push(shape);
    }

    Ok(BucklingResult3D {
        load_factors,
        mode_shapes,
        n_dof: n,
        axial_forces: axial,
    })
}

/// Consistent 12×12 local geometric stiffness of a beam element carrying axial
/// force `n` (tension positive) over length `l`.
///
/// DOF order matches [`FrameElement3D::local_stiffness`](crate::frame3d::FrameElement3D::local_stiffness):
/// `[ux_i, uy_i, uz_i, rx_i, ry_i, rz_i, ux_j, uy_j, uz_j, rx_j, ry_j, rz_j]`.
fn geometric_stiffness_local(n: f64, l: f64) -> [[f64; 12]; 12] {
    let mut kg = [[0.0_f64; 12]; 12];
    let f = n / (30.0 * l);

    // x-y plane (bending about z): DOFs (uy_i, rz_i, uy_j, rz_j), θ_z = +dv/dx.
    let xy_dof = [1usize, 5, 7, 11];
    let xy = [
        [36.0, 3.0 * l, -36.0, 3.0 * l],
        [3.0 * l, 4.0 * l * l, -3.0 * l, -l * l],
        [-36.0, -3.0 * l, 36.0, -3.0 * l],
        [3.0 * l, -l * l, -3.0 * l, 4.0 * l * l],
    ];
    for a in 0..4 {
        for b in 0..4 {
            kg[xy_dof[a]][xy_dof[b]] += f * xy[a][b];
        }
    }

    // x-z plane (bending about y): DOFs (uz_i, ry_i, uz_j, ry_j), θ_y = −dw/dx.
    // The sign of the slope is opposite to the x-y plane, so the linear terms
    // flip sign.
    let xz_dof = [2usize, 4, 8, 10];
    let xz = [
        [36.0, -3.0 * l, -36.0, -3.0 * l],
        [-3.0 * l, 4.0 * l * l, 3.0 * l, -l * l],
        [-36.0, 3.0 * l, 36.0, 3.0 * l],
        [-3.0 * l, -l * l, 3.0 * l, 4.0 * l * l],
    ];
    for a in 0..4 {
        for b in 0..4 {
            kg[xz_dof[a]][xz_dof[b]] += f * xz[a][b];
        }
    }

    kg
}

/// Cholesky factorisation `A = L·Lᵀ` of a symmetric positive-definite `n×n`
/// row-major matrix; returns the lower-triangular factor `L` (row-major).
/// `None` if `A` is not positive definite.
fn cholesky(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut l = vec![0.0_f64; n * n];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[i * n + j];
            for kk in 0..j {
                s -= l[i * n + kk] * l[j * n + kk];
            }
            if i == j {
                if !(s > 0.0) {
                    return None;
                }
                l[i * n + i] = s.sqrt();
            } else {
                l[i * n + j] = s / l[j * n + j];
            }
        }
    }
    Some(l)
}

/// Solve `L·X = B` for lower-triangular `L` (row-major `n×n`), `B` row-major
/// `n×nrhs`.  Returns `X` (row-major `n×nrhs`).
fn forward_solve_lower(l: &[f64], n: usize, b: &[f64], nrhs: usize) -> Vec<f64> {
    let mut x = vec![0.0_f64; n * nrhs];
    for i in 0..n {
        for c in 0..nrhs {
            let mut s = b[i * nrhs + c];
            for kk in 0..i {
                s -= l[i * n + kk] * x[kk * nrhs + c];
            }
            x[i * nrhs + c] = s / l[i * n + i];
        }
    }
    x
}

/// Solve `Lᵀ·x = b` for lower-triangular `L` (row-major `n×n`).  Returns `x`.
fn back_solve_lower_transpose(l: &[f64], n: usize, b: &[f64]) -> Vec<f64> {
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut s = b[i];
        for kk in i + 1..n {
            s -= l[kk * n + i] * x[kk];
        }
        x[i] = s / l[i * n + i];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameSection3D};

    fn section(e: f64, g: f64, a: f64, iy: f64, iz: f64, j: f64) -> FrameSection3D {
        FrameSection3D::new(e, g, a, iy, iz, j).unwrap()
    }

    /// A straight column along global X, meshed into `n` members, with `Rx`
    /// restrained at every node to isolate the two bending families.
    fn column(n: usize, l: f64, sec: FrameSection3D) -> FrameModel3D {
        let mut m = FrameModel3D::new();
        for i in 0..=n {
            m.add_node(l * i as f64 / n as f64, 0.0, 0.0).unwrap();
        }
        for i in 0..n {
            m.add_member(i, i + 1, sec, [0.0, 1.0, 0.0]).unwrap();
        }
        for node in 0..=n {
            m.fix_dof(node, Dof3D::Rx, 0.0).unwrap();
        }
        m
    }

    #[test]
    fn pinned_pinned_column_matches_euler() {
        let (l, e) = (5.0, 200.0e9);
        let (a, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let n = 20;
        let mut m = column(n, l, section(e, e / 2.6, a, i, i, j));
        // Pin both ends: restrain all translations at each end (torsion Rx is
        // already restrained), leaving both bending rotations free.
        for d in [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz] {
            m.fix_dof(0, d, 0.0).unwrap();
        }
        m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        m.fix_dof(n, Dof3D::Uz, 0.0).unwrap();
        // Node `n` keeps `Ux` free; push it in −x to compress the column.
        let p = 1.0e5;
        m.add_nodal_load(n, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

        let res = m.buckling(1).unwrap();
        // Reference state must be compressive (tension positive ⇒ negative).
        assert!(res.axial_forces.iter().all(|&nx| nx < 0.0));

        let pcr = res.critical_load_factor().unwrap() * p;
        let analytic = std::f64::consts::PI.powi(2) * e * i / (l * l);
        let rel = (pcr - analytic).abs() / analytic;
        assert!(rel < 0.02, "Pcr {pcr} vs Euler {analytic} (rel {rel})");
    }

    #[test]
    fn cantilever_column_matches_euler() {
        let (l, e) = (4.0, 200.0e9);
        let (a, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let n = 20;
        let mut m = column(n, l, section(e, e / 2.6, a, i, i, j));
        m.fix_node(0).unwrap();
        let p = 1.0e5;
        m.add_nodal_load(n, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

        let res = m.buckling(1).unwrap();
        let pcr = res.critical_load_factor().unwrap() * p;
        let analytic = std::f64::consts::PI.powi(2) * e * i / (4.0 * l * l);
        let rel = (pcr - analytic).abs() / analytic;
        assert!(rel < 0.03, "Pcr {pcr} vs Euler {analytic} (rel {rel})");
    }

    #[test]
    fn critical_factor_scales_inversely_with_reference_load() {
        let (l, e) = (5.0, 200.0e9);
        let (a, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let n = 8;

        let build = |p: f64| {
            let mut m = column(n, l, section(e, e / 2.6, a, i, i, j));
            m.fix_node(0).unwrap();
            m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
            m.fix_dof(n, Dof3D::Uz, 0.0).unwrap();
            m.add_nodal_load(n, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
            m
        };

        let r1 = build(1.0e5).buckling(1).unwrap();
        let r2 = build(2.0e5).buckling(1).unwrap();
        let l1 = r1.critical_load_factor().unwrap();
        let l2 = r2.critical_load_factor().unwrap();
        // λ ∝ 1/P_ref, so the critical load is invariant.
        assert!((l1 - 2.0 * l2).abs() / l1 < 1e-6, "{l1} vs {l2}");
    }

    #[test]
    fn mode_shape_is_normalised() {
        let (l, e) = (5.0, 200.0e9);
        let (a, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let n = 8;
        let mut m = column(n, l, section(e, e / 2.6, a, i, i, j));
        m.fix_node(0).unwrap();
        m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        m.fix_dof(n, Dof3D::Uz, 0.0).unwrap();
        m.add_nodal_load(n, -1.0e5, 0.0, 0.0, 0.0, 0.0, 0.0)
            .unwrap();

        let res = m.buckling(2).unwrap();
        assert_eq!(res.len(), 2);
        for shape in &res.mode_shapes {
            let max_abs = shape.iter().fold(0.0_f64, |acc, v| acc.max(v.abs()));
            assert!((max_abs - 1.0).abs() < 1e-12, "max abs {max_abs}");
            assert_eq!(shape.len(), res.n_dof);
        }
        // Second mode must have a higher factor than the first.
        assert!(res.load_factors[0] <= res.load_factors[1]);
    }

    #[test]
    fn tensile_reference_state_has_no_buckling() {
        let (l, e) = (5.0, 200.0e9);
        let (a, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let n = 4;
        let mut m = column(n, l, section(e, e / 2.6, a, i, i, j));
        m.fix_node(0).unwrap();
        m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        m.fix_dof(n, Dof3D::Uz, 0.0).unwrap();
        // Pull instead of push: N > 0 everywhere.
        m.add_nodal_load(n, 1.0e5, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

        let err = m.buckling(1).unwrap_err();
        assert!(matches!(err, FemError::InvalidModel(_)), "got {err:?}");
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        let sec = section(200.0e9, 77.0e9, 0.01, 1.0e-5, 1.0e-5, 2.0e-5);

        // n_modes = 0.
        let mut m = column(2, 3.0, sec);
        m.fix_node(0).unwrap();
        assert!(matches!(m.buckling(0), Err(FemError::InvalidInput(_))));

        // No members.
        let mut empty = FrameModel3D::new();
        empty.add_node(0.0, 0.0, 0.0).unwrap();
        empty.add_node(1.0, 0.0, 0.0).unwrap();
        assert!(matches!(empty.buckling(1), Err(FemError::InvalidModel(_))));
    }
}
