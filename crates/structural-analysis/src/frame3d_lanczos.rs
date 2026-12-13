//! Shift-invert block Lanczos for the generalized symmetric eigenproblem.
//!
//! Solves `B·x = μ·A·x` with `A` symmetric positive definite (already
//! factorised by the caller) and `B` symmetric, possibly semi-definite
//! (lumped masses without rotary inertia) or indefinite (`−K_G`).  The
//! operator `Op = A⁻¹·B` is self-adjoint in the `A`-inner product, so a
//! block Krylov basis `Q` (`QᵀAQ = I`) gives the projected matrix
//! `T = QᵀB·Q` without any recurrence coefficients.
//!
//! * modal analysis: `A = K − σM`, `B = M`, `μ = 1/(ω² − σ)`;
//! * buckling: `A = K`, `B = −K_G`, `μ = 1/λ`.
//!
//! The method is a block Lanczos with **full re-orthogonalisation**
//! (classical Gram–Schmidt applied twice in the `A`-inner product against
//! the whole basis) and **thick restarts**:
//!
//! 1. the basis is extended block by block with `Op` applied to the newest
//!    block (rank-revealing, pivoted: a numerically dependent direction is
//!    dropped and replaced by `Op·random`, which is how exactly repeated
//!    eigenvalues beyond the block size and invariant subspaces are handled);
//! 2. at `m_max` columns the Rayleigh–Ritz pairs of `T` (Householder
//!    tridiagonalisation + implicit QL) are tested with the true residual
//!    `‖Op·y − μ·y‖_A ≤ tol·|μ|`;
//! 3. until all wanted pairs pass, the best `nev + block` Ritz vectors are
//!    kept (thick restart, no locking — locked approximate vectors would
//!    put a deflation-error floor of the order of the tolerance on the
//!    remaining residuals) and the basis is re-extended from their
//!    residual block.
//!
//! Every basis vector is an `Op` image, so components along massless
//! (infinite-eigenvalue) directions stay at round-off level.  When
//! `Op·random` has no component outside the basis any more the whole range
//! of `Op` has been spanned (`exhausted`): every Ritz pair is then exact.

use super::FemError;
use section_properties::fea::{SparseMatrix, solver::LinearSolver};

/// Which end of the `μ` spectrum is wanted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Wanted {
    /// Largest algebraic `μ` (smallest positive eigenvalues above the shift).
    Largest,
    /// Largest `|μ|` (smallest `|λ|` of either sign).
    LargestAbs,
}

/// Lanczos run parameters.
#[derive(Debug, Clone, Copy)]
pub(crate) struct LanczosParams {
    /// Number of wanted eigenpairs.
    pub nev: usize,
    /// Block size (≥ 1).
    pub block: usize,
    /// Relative residual tolerance.
    pub tol: f64,
    /// Maximum number of thick restarts.
    pub max_restarts: usize,
    /// Seed of the pseudo-random start / fill vectors.
    pub seed: u64,
    /// Wanted end of the spectrum.
    pub wanted: Wanted,
}

/// Lanczos result: `mu` sorted by the wanted ordering (descending).
#[derive(Debug, Clone, Default)]
pub(crate) struct LanczosOut {
    /// Ritz values `μ` of `Op`.
    pub mu: Vec<f64>,
    /// Ritz vectors, mutually `A`-orthonormal.
    pub x: Vec<Vec<f64>>,
    /// Block steps (applications of `Op` to one block).
    pub steps: usize,
    /// Thick restarts.
    pub restarts: usize,
    /// All `nev` pairs converged (or the range of `Op` was exhausted).
    pub converged: bool,
    /// The whole range of `Op` was spanned.
    pub exhausted: bool,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn axpy(y: &mut [f64], a: f64, x: &[f64]) {
    for (yi, xi) in y.iter_mut().zip(x) {
        *yi += a * xi;
    }
}

fn a_norm(a: &SparseMatrix, v: &[f64]) -> f64 {
    dot(v, &a.matvec(v)).max(0.0).sqrt()
}

/// Deterministic pseudo-random vector in (−½, ½).
fn pseudo_random(n: usize, seed: u64) -> Vec<f64> {
    let mut s = seed
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(0x2545_F491_4F6C_DD1D);
    (0..n)
        .map(|_| {
            s = s
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((s >> 11) as f64 / (1u64 << 53) as f64) - 0.5
        })
        .collect()
}

/// `v ← (I − U·Uᵀ·A)·v` against every set, applied twice (CGS2).
fn a_orthogonalize(a: &SparseMatrix, v: &mut [f64], sets: &[&[Vec<f64>]]) {
    for _ in 0..2 {
        let av = a.matvec(v);
        let mut coef: Vec<(usize, usize, f64)> = Vec::new();
        for (si, set) in sets.iter().enumerate() {
            for (ui, u) in set.iter().enumerate() {
                coef.push((si, ui, dot(u, &av)));
            }
        }
        for (si, ui, c) in coef {
            if c != 0.0 {
                axpy(v, -c, &sets[si][ui]);
            }
        }
    }
}

struct Krylov<'a> {
    a: &'a SparseMatrix,
    b: &'a SparseMatrix,
    solver: &'a dyn LinearSolver,
    n: usize,
    q: Vec<Vec<f64>>,
    w: Vec<Vec<f64>>,
    t: Vec<Vec<f64>>,
    seed: u64,
    exhausted: bool,
}

impl Krylov<'_> {
    fn op(&self, v: &[f64]) -> Result<Vec<f64>, FemError> {
        Ok(self.solver.solve(&self.b.matvec(v))?)
    }

    /// Append the `A`-normalised vector `q` (orthogonal to the basis).
    fn push(&mut self, q: Vec<f64>) -> Result<(), FemError> {
        let bq = self.b.matvec(&q);
        let w = self.solver.solve(&bq)?;
        let j = self.q.len();
        for row in self.t.iter_mut() {
            row.push(0.0);
        }
        let mut row = vec![0.0; j + 1];
        for i in 0..j {
            let v = dot(&self.q[i], &bq);
            row[i] = v;
            self.t[i][j] = v;
        }
        row[j] = dot(&q, &bq);
        self.t.push(row);
        self.q.push(q);
        self.w.push(w);
        Ok(())
    }

    /// Add up to `need` new basis vectors from `cands` (pivoted, rank
    /// revealing), then from `Op·random`.  Returns the number added.
    fn expand(&mut self, cands: Vec<Vec<f64>>, need: usize) -> Result<usize, FemError> {
        const DROP: f64 = 1e-10;
        let mut pool: Vec<(Vec<f64>, f64, f64)> = Vec::new(); // (v, ‖orig‖, ‖cur‖)
        for mut v in cands {
            let orig = a_norm(self.a, &v);
            if orig <= 0.0 || !orig.is_finite() {
                continue;
            }
            a_orthogonalize(self.a, &mut v, &[self.q.as_slice()]);
            let cur = a_norm(self.a, &v);
            pool.push((v, orig, cur));
        }
        let mut added = 0;
        while added < need && !pool.is_empty() {
            let (bi, _) = pool
                .iter()
                .enumerate()
                .map(|(i, p)| (i, p.2 / p.1))
                .fold((0, -1.0), |acc, x| if x.1 > acc.1 { x } else { acc });
            let (mut v, orig, cur) = pool.swap_remove(bi);
            if cur <= DROP * orig {
                pool.clear();
                break;
            }
            a_orthogonalize(self.a, &mut v, &[self.q.as_slice()]);
            let nrm = a_norm(self.a, &v);
            if nrm <= DROP * orig {
                continue;
            }
            v.iter_mut().for_each(|x| *x /= nrm);
            // Project the new direction out of the remaining candidates.
            let av = self.a.matvec(&v);
            for p in pool.iter_mut() {
                let c = dot(&p.0, &av);
                axpy(&mut p.0, -c, &v);
                p.2 = a_norm(self.a, &p.0);
            }
            self.push(v)?;
            added += 1;
        }
        let mut failures = 0;
        while added < need {
            self.seed = self.seed.wrapping_add(1);
            let r = pseudo_random(self.n, self.seed);
            let mut v = self.op(&r)?;
            let orig = a_norm(self.a, &v);
            if orig <= 0.0 || !orig.is_finite() {
                return Err(FemError::InvalidModel(
                    "eigenvalue analysis: the mass / geometric matrix is zero".into(),
                ));
            }
            a_orthogonalize(self.a, &mut v, &[self.q.as_slice()]);
            let nrm = a_norm(self.a, &v);
            if nrm <= DROP * orig {
                failures += 1;
                if failures >= 3 {
                    self.exhausted = true;
                    break;
                }
                continue;
            }
            v.iter_mut().for_each(|x| *x /= nrm);
            self.push(v)?;
            added += 1;
        }
        Ok(added)
    }

    fn combine(vs: &[Vec<f64>], s: &[f64], n: usize) -> Vec<f64> {
        let mut out = vec![0.0; n];
        for (v, c) in vs.iter().zip(s) {
            if *c != 0.0 {
                axpy(&mut out, *c, v);
            }
        }
        out
    }
}

/// Shift-invert block Lanczos on `Op = A⁻¹B` (`solver` = factorised `A`).
/// `init` are optional start vectors (e.g. the eigenvectors of a previous
/// run that the Sturm check found incomplete); the start block is filled
/// up with `Op·random`.
pub(crate) fn block_lanczos(
    a: &SparseMatrix,
    b: &SparseMatrix,
    solver: &dyn LinearSolver,
    init: &[Vec<f64>],
    p: &LanczosParams,
) -> Result<LanczosOut, FemError> {
    let n = a.n;
    let nev = p.nev.min(n);
    let mut out = LanczosOut::default();
    if nev == 0 {
        out.converged = true;
        out.exhausted = true;
        return Ok(out);
    }
    let bs = p.block.max(1).min(n);
    let key = |m: f64| match p.wanted {
        Wanted::Largest => m,
        Wanted::LargestAbs => m.abs(),
    };
    let mut kr = Krylov {
        a,
        b,
        solver,
        n,
        q: Vec::new(),
        w: Vec::new(),
        t: Vec::new(),
        seed: p.seed.wrapping_mul(1_000_003),
        exhausted: false,
    };
    // Basis size per cycle and Ritz vectors kept on a thick restart.
    let m_max = (2 * nev + 4 * bs).max(8 * bs).min(n);
    let keep_n = (nev + bs).min(m_max.saturating_sub(bs)).max(1);
    // Start block: the given vectors (A-orthonormalised), then Op·random.
    if !init.is_empty() {
        kr.expand(init.to_vec(), init.len().min(m_max))?;
    }
    if kr.q.len() < bs {
        kr.expand(Vec::new(), bs - kr.q.len())?;
    }
    out.steps += 1;
    let mut cand_start = 0usize;
    let mut best: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut converged = false;
    loop {
        while kr.q.len() < m_max && !kr.exhausted {
            let cands: Vec<Vec<f64>> = kr.w[cand_start..].to_vec();
            cand_start = kr.q.len();
            let need = bs.min(m_max - kr.q.len());
            kr.expand(cands, need)?;
            out.steps += 1;
        }
        let m = kr.q.len();
        if m == 0 {
            kr.exhausted = true;
            converged = true;
            break;
        }
        let (theta, s) = sym_eig(&kr.t);
        let mut order: Vec<usize> = (0..m).collect();
        order.sort_by(|&i, &j| {
            key(theta[j])
                .partial_cmp(&key(theta[i]))
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let top = theta
            .iter()
            .fold(0.0f64, |acc, t| acc.max(t.abs()))
            .max(1e-300);
        let col = |c: usize| -> Vec<f64> { (0..m).map(|r| s[r][c]).collect() };
        // Residual test of the wanted Ritz pairs (no locking: converged
        // vectors stay in the basis, so the restarted space never carries
        // a deflation error).
        best.clear();
        let mut all_ok = true;
        for &c in order.iter().take(nev) {
            if p.wanted == Wanted::Largest && theta[c] <= 1e-12 * top {
                // Only non-positive μ remain (e.g. buckling with too few
                // compressed directions): they are not wanted.
                break;
            }
            let sc = col(c);
            let y = Krylov::combine(&kr.q, &sc, n);
            if !kr.exhausted && all_ok {
                let mut r = Krylov::combine(&kr.w, &sc, n);
                axpy(&mut r, -theta[c], &y);
                let res = a_norm(a, &r);
                if res > p.tol * theta[c].abs().max(1e-10 * top) {
                    all_ok = false;
                }
            }
            best.push((theta[c], y));
        }
        if all_ok {
            converged = true;
            break;
        }
        if out.restarts >= p.max_restarts {
            break;
        }
        // Thick restart: keep the best Ritz vectors.
        out.restarts += 1;
        let keep: Vec<usize> = order.iter().copied().take(keep_n.min(m)).collect();
        let mut q = Vec::with_capacity(keep.len());
        let mut w = Vec::with_capacity(keep.len());
        for &c in &keep {
            let sc = col(c);
            q.push(Krylov::combine(&kr.q, &sc, n));
            w.push(Krylov::combine(&kr.w, &sc, n));
        }
        let k = keep.len();
        let mut t = vec![vec![0.0; k]; k];
        for (i, &c) in keep.iter().enumerate() {
            t[i][i] = theta[c];
        }
        kr.q = q;
        kr.w = w;
        kr.t = t;
        cand_start = 0;
    }
    for (mu, y) in best {
        out.mu.push(mu);
        out.x.push(y);
    }
    out.converged = converged;
    out.exhausted = kr.exhausted;
    Ok(out)
}

/// Dense symmetric eigen-decomposition (Householder tridiagonalisation +
/// implicit QL, after JAMA / EISPACK `tred2`/`tql2`).  Returns
/// `(eigenvalues, eigenvectors as columns v[row][col])`, ascending.
#[allow(clippy::needless_range_loop)]
pub(crate) fn sym_eig(a: &[Vec<f64>]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    if n == 0 {
        return (Vec::new(), Vec::new());
    }
    let mut v: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| 0.5 * (a[i][j] + a[j][i])).collect())
        .collect();
    let mut d = vec![0.0; n];
    let mut e = vec![0.0; n];
    // tred2
    d.copy_from_slice(&v[n - 1]);
    for i in (1..n).rev() {
        let mut scale = 0.0;
        let mut h = 0.0;
        for k in 0..i {
            scale += d[k].abs();
        }
        if scale == 0.0 {
            e[i] = d[i - 1];
            for j in 0..i {
                d[j] = v[i - 1][j];
                v[i][j] = 0.0;
                v[j][i] = 0.0;
            }
        } else {
            for k in 0..i {
                d[k] /= scale;
                h += d[k] * d[k];
            }
            let mut f = d[i - 1];
            let mut g = h.sqrt();
            if f > 0.0 {
                g = -g;
            }
            e[i] = scale * g;
            h -= f * g;
            d[i - 1] = f - g;
            for j in 0..i {
                e[j] = 0.0;
            }
            for j in 0..i {
                f = d[j];
                v[j][i] = f;
                g = e[j] + v[j][j] * f;
                for k in (j + 1)..i {
                    g += v[k][j] * d[k];
                    e[k] += v[k][j] * f;
                }
                e[j] = g;
            }
            f = 0.0;
            for j in 0..i {
                e[j] /= h;
                f += e[j] * d[j];
            }
            let hh = f / (h + h);
            for j in 0..i {
                e[j] -= hh * d[j];
            }
            for j in 0..i {
                f = d[j];
                g = e[j];
                for k in j..i {
                    v[k][j] -= f * e[k] + g * d[k];
                }
                d[j] = v[i - 1][j];
                v[i][j] = 0.0;
            }
        }
        d[i] = h;
    }
    for i in 0..(n - 1) {
        v[n - 1][i] = v[i][i];
        v[i][i] = 1.0;
        let h = d[i + 1];
        if h != 0.0 {
            for k in 0..=i {
                d[k] = v[k][i + 1] / h;
            }
            for j in 0..=i {
                let mut g = 0.0;
                for k in 0..=i {
                    g += v[k][i + 1] * v[k][j];
                }
                for k in 0..=i {
                    v[k][j] -= g * d[k];
                }
            }
        }
        for k in 0..=i {
            v[k][i + 1] = 0.0;
        }
    }
    for j in 0..n {
        d[j] = v[n - 1][j];
        v[n - 1][j] = 0.0;
    }
    v[n - 1][n - 1] = 1.0;
    e[0] = 0.0;
    // tql2
    for i in 1..n {
        e[i - 1] = e[i];
    }
    e[n - 1] = 0.0;
    let mut f = 0.0;
    let mut tst1 = 0.0f64;
    let eps = f64::EPSILON;
    for l in 0..n {
        tst1 = tst1.max(d[l].abs() + e[l].abs());
        let mut m = l;
        while m < n {
            if e[m].abs() <= eps * tst1 {
                break;
            }
            m += 1;
        }
        if m == n {
            m = n - 1;
        }
        if m > l {
            let mut iter = 0;
            loop {
                iter += 1;
                let mut g = d[l];
                let mut p = (d[l + 1] - g) / (2.0 * e[l]);
                let mut r = p.hypot(1.0);
                if p < 0.0 {
                    r = -r;
                }
                d[l] = e[l] / (p + r);
                d[l + 1] = e[l] * (p + r);
                let dl1 = d[l + 1];
                let mut h = g - d[l];
                for i in (l + 2)..n {
                    d[i] -= h;
                }
                f += h;
                p = d[m];
                let mut c = 1.0;
                let mut c2 = c;
                let mut c3 = c;
                let el1 = e[l + 1];
                let mut s = 0.0;
                let mut s2 = 0.0;
                for i in (l..m).rev() {
                    c3 = c2;
                    c2 = c;
                    s2 = s;
                    g = c * e[i];
                    h = c * p;
                    r = p.hypot(e[i]);
                    e[i + 1] = s * r;
                    s = e[i] / r;
                    c = p / r;
                    p = c * d[i] - s * g;
                    d[i + 1] = h + s * (c * g + s * d[i]);
                    for row in v.iter_mut() {
                        let hk = row[i + 1];
                        row[i + 1] = s * row[i] + c * hk;
                        row[i] = c * row[i] - s * hk;
                    }
                }
                p = -s * s2 * c3 * el1 * e[l] / dl1;
                e[l] = s * p;
                d[l] = c * p;
                if e[l].abs() <= eps * tst1 || iter >= 200 {
                    break;
                }
            }
        }
        d[l] += f;
        e[l] = 0.0;
    }
    // Sort ascending.
    let mut idx: Vec<usize> = (0..n).collect();
    idx.sort_by(|&i, &j| d[i].partial_cmp(&d[j]).unwrap_or(std::cmp::Ordering::Equal));
    let vals: Vec<f64> = idx.iter().map(|&i| d[i]).collect();
    let vecs: Vec<Vec<f64>> = (0..n)
        .map(|r| idx.iter().map(|&c| v[r][c]).collect())
        .collect();
    (vals, vecs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sym_eig_reconstructs_random_matrices() {
        for n in [1usize, 2, 3, 7, 30, 64] {
            let r = pseudo_random(n * n, n as u64);
            let mut a = vec![vec![0.0; n]; n];
            for i in 0..n {
                for j in 0..=i {
                    let v = r[i * n + j];
                    a[i][j] = v;
                    a[j][i] = v;
                }
            }
            // A repeated eigenvalue: add a rank-deficient bump.
            let (l, v) = sym_eig(&a);
            for w in l.windows(2) {
                assert!(w[0] <= w[1]);
            }
            for c in 0..n {
                let mut err = 0.0f64;
                for i in 0..n {
                    let av: f64 = (0..n).map(|k| a[i][k] * v[k][c]).sum();
                    err = err.max((av - l[c] * v[i][c]).abs());
                }
                assert!(err < 1e-12, "n={n} col {c}: {err}");
                for c2 in 0..n {
                    let d: f64 = (0..n).map(|k| v[k][c] * v[k][c2]).sum();
                    let e = if c == c2 { 1.0 } else { 0.0 };
                    assert!((d - e).abs() < 1e-12);
                }
            }
        }
        // Identity (all eigenvalues repeated) and diagonal.
        let id = vec![
            vec![1.0, 0.0, 0.0],
            vec![0.0, 1.0, 0.0],
            vec![0.0, 0.0, 1.0],
        ];
        let (l, _) = sym_eig(&id);
        assert!(l.iter().all(|x| (x - 1.0).abs() < 1e-15));
    }
}
