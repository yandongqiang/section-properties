//! Natural-frequency (**modal / eigenvalue**) analysis for 3-D frames.
//!
//! Solves the undamped free-vibration eigenproblem
//!
//! ```text
//! K φ = ω² M φ
//! ```
//!
//! for the lowest natural frequencies `f = ω / (2π)` and their mode shapes,
//! where `K` is the assembled elastic stiffness (with boundary conditions) and
//! `M` is a **lumped** mass matrix.
//!
//! ## Mass model
//!
//! Mass is lumped at the nodes and is translational only:
//!
//! - each member contributes half of `ρ·A·L` to each end node, in all three
//!   translation directions (set `ρ·A` with
//!   [`FrameModel3D::set_member_mass_per_length`](crate::FrameModel3D::set_member_mass_per_length));
//! - extra point masses may be added with
//!   [`FrameModel3D::add_nodal_mass`](crate::FrameModel3D::add_nodal_mass).
//!
//! Because rotations carry no mass, they are removed from the eigenproblem by
//! **static condensation** (Guyan reduction):
//!
//! ```text
//! K* = K_dd − K_ds · K_ss⁻¹ · K_sd ,   M* = M_dd
//! ```
//!
//! where `d` = dynamic (mass-carrying) and `s` = static (massless) free DOF.
//! The reduced symmetric problem is then solved with a cyclic Jacobi
//! eigensolver.  Mode shapes are expanded back to the full DOF set
//! (`φ_s = −K_ss⁻¹ K_sd φ_d`), are zero on restrained DOFs, and are
//! **mass-normalised**: `φᵀ M φ = 1`.
//!
//! ## Scope
//!
//! Lumped mass, no damping, no prestress/geometric stiffness.  Intended for
//! estimating natural frequencies of the existing 3-D frame element library.

use crate::beam_fem::FemError;
use crate::frame3d::FrameModel3D;
use section_properties::fea::SparseMatrix;

/// Result of a modal analysis.
#[derive(Debug, Clone)]
pub struct ModalResult3D {
    /// Natural frequencies `f = ω / 2π` (Hz), ascending.
    pub frequencies: Vec<f64>,
    /// Mode shapes, one per requested mode; each is a full DOF vector
    /// (`6·node + dof`), mass-normalised (`φᵀ M φ = 1`).
    pub mode_shapes: Vec<Vec<f64>>,
    /// Total number of DOF in the model.
    pub n_dof: usize,
    /// Number of dynamic (mass-carrying) free DOF in the condensed system.
    pub n_dynamic: usize,
}

impl ModalResult3D {
    /// Number of computed modes.
    pub fn len(&self) -> usize {
        self.frequencies.len()
    }

    /// Whether no modes were computed (never the case on success —
    /// `n_modes ≥ 1`).
    pub fn is_empty(&self) -> bool {
        self.frequencies.is_empty()
    }

    /// Natural frequency (Hz) of mode `i`, or `None` if out of range.
    pub fn frequency(&self, i: usize) -> Option<f64> {
        self.frequencies.get(i).copied()
    }

    /// Angular frequency `ω` (rad/s) of mode `i`, or `None` if out of range.
    pub fn circular_frequency(&self, i: usize) -> Option<f64> {
        self.frequencies
            .get(i)
            .map(|f| 2.0 * std::f64::consts::PI * f)
    }

    /// Mode shape `i` (full DOF vector), or `None` if out of range.
    pub fn mode_shape(&self, i: usize) -> Option<&[f64]> {
        self.mode_shapes.get(i).map(Vec::as_slice)
    }

    /// Displacement component `dof` of `node` in mode `i`, or `None` if out of
    /// range.
    pub fn mode_displacement(&self, i: usize, node: usize, dof: usize) -> Option<f64> {
        let shape = self.mode_shapes.get(i)?;
        shape.get(node * 6 + dof).copied()
    }

    /// The (untruncated) period `T = 1/f` of mode `i`, or `None`.
    pub fn period(&self, i: usize) -> Option<f64> {
        self.frequencies
            .get(i)
            .filter(|f| **f > 0.0)
            .map(|f| 1.0 / f)
    }
}

/// Assemble the full-DOF **lumped** mass diagonal for `model`.
///
/// Mass is translational only: each member contributes half of `ρ·A·L` to each
/// end node in all three translation directions (from
/// [`FrameModel3D::member_mass_per_length`](crate::FrameModel3D::member_mass_per_length)),
/// and each node's point masses
/// ([`FrameModel3D::nodal_mass`](crate::FrameModel3D::nodal_mass)) are added on
/// top.  Rotational DOF carry no mass.
pub(crate) fn assemble_lumped_mass(model: &FrameModel3D) -> Vec<f64> {
    let n = model.n_dof();
    let mut mass = vec![0.0_f64; n];
    for mi in 0..model.n_members() {
        let m = model.member(mi).expect("member index in range");
        let ni = m.node_i();
        let nj = m.node_j();
        let pi = model.node(ni).expect("node index in range").coords();
        let pj = model.node(nj).expect("node index in range").coords();
        let mpl = model.member_mass_per_lengths()[mi];
        if mpl > 0.0 {
            let half = 0.5 * mpl * m.length(pi, pj);
            for d in 0..3 {
                mass[model.dof_index(ni, d)] += half;
                mass[model.dof_index(nj, d)] += half;
            }
        }
    }
    for node in 0..model.n_nodes() {
        let nm = model.nodal_masses()[node];
        for d in 0..3 {
            mass[model.dof_index(node, d)] += nm[d];
        }
    }
    mass
}

/// Solve the modal eigenproblem for `model`, returning the lowest `n_modes`
/// natural frequencies and mass-normalised mode shapes.
///
/// See the [module docs](self) for the formulation.
///
/// # Errors
///
/// [`FemError::InvalidModel`] for an empty model (no nodes/members), a model
/// containing shell elements (shells carry no mass, so their inertia would be
/// silently omitted), or a singular condensed stiffness; [`FemError::InvalidInput`] if `n_modes` is
/// zero or exceeds the number of dynamic free DOF.
pub fn solve_modal(model: &FrameModel3D, n_modes: usize) -> Result<ModalResult3D, FemError> {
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
            "modal analysis does not support shell elements, but the model has {} shell(s): \
             shells carry no lumped mass per unit area, so the assembled mass matrix \
             would omit their inertia and the reported frequencies would be wrong",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(FemError::InvalidModel(format!(
            "modal analysis does not support solid elements, but the model has {} solid(s): \
             solids carry no lumped mass per unit volume, so the assembled mass matrix \
             would omit their inertia and the reported frequencies would be wrong",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(FemError::InvalidModel("model has no members".to_string()));
    }

    let n = model.n_dof();

    // --- Assemble global stiffness and the lumped mass diagonal. ------------
    let mut k = SparseMatrix::new(n);
    let mass = assemble_lumped_mass(model);
    for mi in 0..model.n_members() {
        let m = model.member(mi).expect("member index in range");
        let ni = m.node_i();
        let nj = m.node_j();
        let pi = model.node(ni).expect("node index in range").coords();
        let pj = model.node(nj).expect("node index in range").coords();
        let ke = m.global_stiffness(pi, pj)?;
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
        for a in 0..12 {
            for b in 0..12 {
                if ke[a][b] != 0.0 {
                    k.add(map[a], map[b], ke[a][b]);
                }
            }
        }
    }
    k.compress();

    // --- Reduce to free DOFs. ----------------------------------------------
    let fixed = model.restrained_dof_mask();
    let mut free_of_global = vec![-1_i64; n];
    let mut free_global: Vec<usize> = Vec::new();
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

    let row_ptr = k.row_ptr();
    let csr_cols = k.csr_cols();
    let csr_vals = k.csr_vals();
    let mut k_ff = vec![0.0_f64; nf * nf];
    for (fi, &gi) in free_global.iter().enumerate() {
        for idx in row_ptr[gi]..row_ptr[gi + 1] {
            let fj = free_of_global[csr_cols[idx]];
            if fj >= 0 {
                k_ff[fi * nf + fj as usize] += csr_vals[idx];
            }
        }
    }

    // Split free DOFs into dynamic (mass > 0) and static (mass == 0).
    let mut dyn_free: Vec<usize> = Vec::new();
    let mut stat_free: Vec<usize> = Vec::new();
    for (fi, &gi) in free_global.iter().enumerate() {
        if mass[gi] > 0.0 {
            dyn_free.push(fi);
        } else {
            stat_free.push(fi);
        }
    }
    let nd = dyn_free.len();
    let ns = stat_free.len();
    if nd == 0 {
        return Err(FemError::InvalidModel(
            "no mass is defined (set member mass per length or nodal masses)".to_string(),
        ));
    }
    if n_modes > nd {
        return Err(FemError::InvalidInput(format!(
            "requested {n_modes} modes but only {nd} dynamic DOF are available"
        )));
    }

    // --- Static condensation (Guyan). --------------------------------------
    // K_ss (ns×ns), K_sd (ns×nd);  Y = K_ss⁻¹ K_sd ;  K* = K_dd − K_ds Y.
    let mut y = vec![0.0_f64; ns * nd]; // Y, row-major ns×nd
    let mut k_star = vec![0.0_f64; nd * nd];
    // K_dd into k_star.
    for (i, &di) in dyn_free.iter().enumerate() {
        for (j, &dj) in dyn_free.iter().enumerate() {
            k_star[i * nd + j] = k_ff[di * nf + dj];
        }
    }
    if ns > 0 {
        let mut k_ss = vec![0.0_f64; ns * ns];
        for (i, &si) in stat_free.iter().enumerate() {
            for (j, &sj) in stat_free.iter().enumerate() {
                k_ss[i * ns + j] = k_ff[si * nf + sj];
            }
        }
        // Right-hand side K_sd (ns×nd).
        let mut rhs = vec![0.0_f64; ns * nd];
        for (i, &si) in stat_free.iter().enumerate() {
            for (j, &dj) in dyn_free.iter().enumerate() {
                rhs[i * nd + j] = k_ff[si * nf + dj];
            }
        }
        let y_solved = gaussian_solve(&k_ss, ns, rhs, nd).ok_or_else(|| {
            FemError::InvalidModel(
                "condensed (massless) stiffness is singular — check supports".to_string(),
            )
        })?;
        y = y_solved;
        // K_ds · Y (nd×nd), subtracted from K_dd.
        for i in 0..nd {
            let di = dyn_free[i];
            for j in 0..nd {
                let mut s = 0.0;
                for (r, &sr) in stat_free.iter().enumerate() {
                    s += k_ff[di * nf + sr] * y[r * nd + j];
                }
                k_star[i * nd + j] -= s;
            }
        }
    }

    // --- Symmetrise (guards against round-off) and normalise by √m. --------
    for i in 0..nd {
        for j in 0..i {
            let avg = 0.5 * (k_star[i * nd + j] + k_star[j * nd + i]);
            k_star[i * nd + j] = avg;
            k_star[j * nd + i] = avg;
        }
    }
    let inv_sqrt_m: Vec<f64> = dyn_free
        .iter()
        .map(|&fi| 1.0 / mass[free_global[fi]].sqrt())
        .collect();
    let mut a = vec![0.0_f64; nd * nd];
    for i in 0..nd {
        for j in 0..nd {
            a[i * nd + j] = inv_sqrt_m[i] * k_star[i * nd + j] * inv_sqrt_m[j];
        }
    }

    // --- Solve the symmetric standard eigenproblem A y = λ y. --------------
    let (eigenvalues, eigenvectors) = jacobi_eigen(a, nd);

    // Sort ascending by eigenvalue.
    let mut order: Vec<usize> = (0..nd).collect();
    order.sort_by(|&p, &q| eigenvalues[p].partial_cmp(&eigenvalues[q]).unwrap());

    let mut frequencies = Vec::with_capacity(n_modes);
    let mut mode_shapes = Vec::with_capacity(n_modes);
    for &mode in order.iter().take(n_modes) {
        let lambda = eigenvalues[mode].max(0.0);
        frequencies.push(lambda.sqrt() / (2.0 * std::f64::consts::PI));

        // Dynamic part: φ_d,i = y_i / √m_i.
        let phi_d: Vec<f64> = (0..nd)
            .map(|i| inv_sqrt_m[i] * eigenvectors[i * nd + mode])
            .collect();
        // Static part: φ_s = −Y φ_d.
        let mut phi_s = vec![0.0_f64; ns];
        for i in 0..ns {
            let mut s = 0.0;
            for j in 0..nd {
                s += y[i * nd + j] * phi_d[j];
            }
            phi_s[i] = -s;
        }
        // Scatter to the full DOF vector.
        let mut shape = vec![0.0_f64; n];
        for (i, &fi) in dyn_free.iter().enumerate() {
            shape[free_global[fi]] = phi_d[i];
        }
        for (i, &si) in stat_free.iter().enumerate() {
            shape[free_global[si]] = phi_s[i];
        }
        mode_shapes.push(shape);
    }

    Ok(ModalResult3D {
        frequencies,
        mode_shapes,
        n_dof: n,
        n_dynamic: nd,
    })
}

/// Solve `A X = B` by Gaussian elimination with partial pivoting.
///
/// `a` is row-major `n×n`; `b` is row-major `n×nrhs`.  Returns `None` if `A`
/// is singular.
fn gaussian_solve(a: &[f64], n: usize, mut b: Vec<f64>, nrhs: usize) -> Option<Vec<f64>> {
    let mut a = a.to_vec();
    for col in 0..n {
        let mut pivot = col;
        let mut best = a[col * n + col].abs();
        for r in col + 1..n {
            let v = a[r * n + col].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if best <= 1e-300 {
            return None;
        }
        if pivot != col {
            for k in 0..n {
                a.swap(col * n + k, pivot * n + k);
            }
            for k in 0..nrhs {
                b.swap(col * nrhs + k, pivot * nrhs + k);
            }
        }
        let d = a[col * n + col];
        for r in col + 1..n {
            let f = a[r * n + col] / d;
            if f != 0.0 {
                for k in col..n {
                    a[r * n + k] -= f * a[col * n + k];
                }
                for k in 0..nrhs {
                    b[r * nrhs + k] -= f * b[col * nrhs + k];
                }
            }
        }
    }
    for col in (0..n).rev() {
        let d = a[col * n + col];
        for k in 0..nrhs {
            b[col * nrhs + k] /= d;
        }
        for r in 0..col {
            let f = a[r * n + col];
            if f != 0.0 {
                for k in 0..nrhs {
                    b[r * nrhs + k] -= f * b[col * nrhs + k];
                }
            }
        }
    }
    Some(b)
}

/// Cyclic Jacobi eigenvalue decomposition of a symmetric matrix.
///
/// `a` is row-major `n×n`.  Returns `(eigenvalues, eigenvectors)` where the
/// eigenvector for eigenvalue `k` is column `k` of the row-major `n×n`
/// eigenvector matrix.
pub(crate) fn jacobi_eigen(mut a: Vec<f64>, n: usize) -> (Vec<f64>, Vec<f64>) {
    let mut v = vec![0.0_f64; n * n];
    for i in 0..n {
        v[i * n + i] = 1.0;
    }
    for _ in 0..100 {
        let mut off = 0.0;
        for p in 0..n {
            for q in p + 1..n {
                off += a[p * n + q] * a[p * n + q];
            }
        }
        if off.sqrt() <= 1e-14 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = a[p * n + q];
                if apq.abs() <= 1e-300 {
                    continue;
                }
                let app = a[p * n + p];
                let aqq = a[q * n + q];
                let theta = (aqq - app) / (2.0 * apq);
                let t = if theta >= 0.0 {
                    1.0 / (theta + (theta * theta + 1.0).sqrt())
                } else {
                    -1.0 / (-theta + (theta * theta + 1.0).sqrt())
                };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let akp = a[k * n + p];
                    let akq = a[k * n + q];
                    a[k * n + p] = c * akp - s * akq;
                    a[k * n + q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let apk = a[p * n + k];
                    let aqk = a[q * n + k];
                    a[p * n + k] = c * apk - s * aqk;
                    a[q * n + k] = s * apk + c * aqk;
                }
                for k in 0..n {
                    let vkp = v[k * n + p];
                    let vkq = v[k * n + q];
                    v[k * n + p] = c * vkp - s * vkq;
                    v[k * n + q] = s * vkp + c * vkq;
                }
            }
        }
    }
    let eig = (0..n).map(|i| a[i * n + i]).collect();
    (eig, v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameSection3D};

    fn section(e: f64, g: f64, a: f64, iy: f64, iz: f64, j: f64) -> FrameSection3D {
        FrameSection3D::new(e, g, a, iy, iz, j).unwrap()
    }

    /// A straight beam along global X, meshed into `n` members.
    fn beam(n: usize, l: f64, sec: FrameSection3D, mpl: f64) -> FrameModel3D {
        let mut m = FrameModel3D::new();
        for i in 0..=n {
            m.add_node(l * i as f64 / n as f64, 0.0, 0.0).unwrap();
        }
        for i in 0..n {
            m.add_member(i, i + 1, sec, [0.0, 1.0, 0.0]).unwrap();
            m.set_member_mass_per_length(i, mpl).unwrap();
        }
        m
    }

    #[test]
    fn cantilever_frequencies_match_analytic() {
        let (l, e, g) = (1.0, 200.0e9, 200.0e9 / 2.6);
        let (a, i, j) = (0.01, 8.333_333e-6, 1.406e-5);
        let mpl = 78.5; // ρ·A
        let n = 20;
        let mut m = beam(n, l, section(e, g, a, i, i, j), mpl);
        // Clamp the root; restrain torsion (Rx) along the beam to isolate the
        // two bending families.
        m.fix_node(0).unwrap();
        for node in 0..=n {
            m.fix_dof(node, Dof3D::Rx, 0.0).unwrap();
        }
        let res = m.modal(4).unwrap();

        // ω1 = 1.875104² · √(E·I / (ρA·L⁴));  f = ω / 2π.
        let omega = 1.875_104_3_f64.powi(2) * (e * i / (mpl * l.powi(4))).sqrt();
        let f1 = omega / (2.0 * std::f64::consts::PI);
        let rel = (res.frequencies[0] - f1).abs() / f1;
        assert!(
            rel < 0.03,
            "f1 {} vs analytic {f1} (rel {rel})",
            res.frequencies[0]
        );
        // The two bending planes are identical → degenerate first pair.
        assert!((res.frequencies[1] - res.frequencies[0]).abs() / f1 < 1e-3);
        // Ascending order.
        for w in res.frequencies.windows(2) {
            assert!(w[1] >= w[0]);
        }
    }

    #[test]
    fn simply_supported_frequency_matches_analytic() {
        let (l, e, g) = (2.0, 210.0e9, 210.0e9 / 2.6);
        let (a, i, j) = (0.02, 2.0e-5, 3.0e-5);
        let mpl = 100.0;
        let n = 20;
        let mut m = beam(n, l, section(e, g, a, i, i, j), mpl);
        // Simply supported: Ux,Uy,Uz at node 0; Uy,Uz at the far end; restrain
        // torsion (Rx) at both ends.
        m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
        for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx] {
            m.fix_dof(0, d, 0.0).unwrap();
            m.fix_dof(n, d, 0.0).unwrap();
        }
        let res = m.modal(3).unwrap();

        // ω1 = π² · √(E·I / (ρA·L⁴)).
        let omega = std::f64::consts::PI.powi(2) * (e * i / (mpl * l.powi(4))).sqrt();
        let f1 = omega / (2.0 * std::f64::consts::PI);
        let rel = (res.frequencies[0] - f1).abs() / f1;
        assert!(
            rel < 0.03,
            "f1 {} vs analytic {f1} (rel {rel})",
            res.frequencies[0]
        );
    }

    #[test]
    fn mode_shapes_are_mass_normalised() {
        let (l, e, g) = (1.5, 200.0e9, 200.0e9 / 2.6);
        let (a, i, j) = (0.01, 8.0e-6, 1.4e-5);
        let mpl = 60.0;
        let n = 8;
        let mut m = beam(n, l, section(e, g, a, i, i, j), mpl);
        m.fix_node(0).unwrap();
        let res = m.modal(3).unwrap();

        // Rebuild the lumped mass diagonal and check φᵀ M φ = 1.
        let mut mass = vec![0.0_f64; res.n_dof];
        for mi in 0..m.n_members() {
            let elem = m.member(mi).unwrap();
            let ni = elem.node_i();
            let nj = elem.node_j();
            let pi = m.node(ni).unwrap().coords();
            let pj = m.node(nj).unwrap().coords();
            let half = 0.5 * mpl * elem.length(pi, pj);
            for d in 0..3 {
                mass[m.dof_index(ni, d)] += half;
                mass[m.dof_index(nj, d)] += half;
            }
        }
        for shape in &res.mode_shapes {
            let modal_mass: f64 = (0..res.n_dof).map(|i| mass[i] * shape[i] * shape[i]).sum();
            assert!(
                (modal_mass - 1.0).abs() < 1e-8,
                "modal mass {modal_mass} (expected 1)"
            );
        }
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        let sec = section(200.0e9, 200.0e9 / 2.6, 0.01, 1e-5, 1e-5, 1e-5);
        let mut m = beam(4, 1.0, sec, 50.0);
        m.fix_node(0).unwrap();
        assert!(m.modal(0).is_err(), "zero modes must be rejected");
        // Requesting more modes than dynamic DOF must fail: with all rotations
        // condensed, only translational DOFs carry mass.
        assert!(m.modal(1000).is_err());

        // A model with no mass.
        let mut bare = FrameModel3D::new();
        bare.add_node(0.0, 0.0, 0.0).unwrap();
        bare.add_node(1.0, 0.0, 0.0).unwrap();
        bare.add_member(0, 1, sec, [0.0, 1.0, 0.0]).unwrap();
        bare.fix_node(0).unwrap();
        assert!(bare.modal(1).is_err(), "no mass must be rejected");
    }

    #[test]
    fn nodal_mass_lowers_frequency() {
        let (l, e, g) = (1.0, 200.0e9, 200.0e9 / 2.6);
        let (a, i, j) = (0.01, 8.333e-6, 1.4e-5);
        let mpl = 78.5;
        let n = 10;
        let mk = |nodal: f64| {
            let mut m = beam(n, l, section(e, g, a, i, i, j), mpl);
            m.fix_node(0).unwrap();
            for node in 0..=n {
                m.fix_dof(node, Dof3D::Rx, 0.0).unwrap();
            }
            if nodal > 0.0 {
                let tip = n;
                m.add_nodal_mass(tip, nodal).unwrap();
            }
            m.modal(1).unwrap().frequencies[0]
        };
        let f0 = mk(0.0);
        let f1 = mk(5.0);
        assert!(f1 < f0, "added tip mass must lower the frequency");
    }
}
