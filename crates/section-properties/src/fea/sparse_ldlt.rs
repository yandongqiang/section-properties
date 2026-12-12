//! Sparse LDLᵀ direct solver with minimum-degree ordering.
//!
//! Intended for symmetric positive-definite FE matrices (e.g. the node-pinned
//! warping Laplacian). Compared with the profile (skyline) solver it does not
//! depend on the mesh having a small bandwidth: a minimum-degree ordering
//! keeps the factor sparse for any 2D mesh, including sliver/fan meshes whose
//! RCM profile is large.
//!
//! Factor once with [`SparseLdlt::factor`], solve any number of right-hand
//! sides with [`SparseLdlt::solve`].

use super::{FemError, PIVOT_TOL_BASE, SparseMatrix};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Sparse LDLᵀ factorization `P A Pᵀ = L D Lᵀ` (unit lower-triangular `L`
/// stored by columns, strictly below the diagonal).
#[derive(Debug, Clone)]
pub struct SparseLdlt {
    n: usize,
    /// `perm[new] = old`.
    perm: Vec<usize>,
    col_ptr: Vec<usize>,
    row_idx: Vec<usize>,
    vals: Vec<f64>,
    diag: Vec<f64>,
}

/// Minimum-degree elimination on the explicit elimination graph.
///
/// Returns the elimination order (`perm[new] = old`). The column structure
/// of `L` is recomputed afterwards from the elimination tree.
fn minimum_degree(n: usize, mut adj: Vec<Vec<usize>>) -> Vec<usize> {
    let mut eliminated = vec![false; n];
    let mut heap: BinaryHeap<Reverse<(usize, usize)>> =
        (0..n).map(|v| Reverse((adj[v].len(), v))).collect();
    let mut perm = Vec::with_capacity(n);
    let mut merged: Vec<usize> = Vec::new();
    while let Some(Reverse((deg, v))) = heap.pop() {
        if eliminated[v] || deg != adj[v].len() {
            continue; // stale heap entry
        }
        eliminated[v] = true;
        perm.push(v);
        let nbrs = std::mem::take(&mut adj[v]);
        for &u in &nbrs {
            // adj[u] := (adj[u] ∪ nbrs) \ {u, v}, kept sorted.
            let au = &adj[u];
            merged.clear();
            merged.reserve(au.len() + nbrs.len());
            let (mut i, mut j) = (0, 0);
            while i < au.len() || j < nbrs.len() {
                let next = if j >= nbrs.len() || (i < au.len() && au[i] < nbrs[j]) {
                    i += 1;
                    au[i - 1]
                } else if i >= au.len() || nbrs[j] < au[i] {
                    j += 1;
                    nbrs[j - 1]
                } else {
                    i += 1;
                    j += 1;
                    au[i - 1]
                };
                if next != u && next != v {
                    merged.push(next);
                }
            }
            std::mem::swap(&mut adj[u], &mut merged);
            heap.push(Reverse((adj[u].len(), u)));
        }
    }
    perm
}

impl SparseLdlt {
    /// Factor a symmetric positive-definite matrix. Only the symmetric
    /// structure of `A + Aᵀ` and the lower-triangle values (`row ≥ col` in
    /// the permuted order, taken from the full symmetric storage) are used.
    pub fn factor(matrix: &SparseMatrix) -> Result<Self, FemError> {
        let n = matrix.n;
        let owned;
        let m = if matrix.compressed {
            matrix
        } else {
            let mut c = matrix.clone();
            c.compress();
            owned = c;
            &owned
        };
        let (row_ptr, cols, vals) = (&m.row_ptr, &m.csr_cols, &m.csr_vals);

        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut matrix_scale = 0.0f64;
        for r in 0..n {
            for idx in row_ptr[r]..row_ptr[r + 1] {
                let c = cols[idx];
                matrix_scale = matrix_scale.max(vals[idx].abs());
                if r != c {
                    adj[r].push(c);
                    adj[c].push(r);
                }
            }
        }
        for a in adj.iter_mut() {
            a.sort_unstable();
            a.dedup();
        }
        let perm = minimum_degree(n, adj);
        let mut old_to_new = vec![0usize; n];
        for (new_idx, &old) in perm.iter().enumerate() {
            old_to_new[old] = new_idx;
        }

        // Symbolic factorization via the elimination tree: the pattern of
        // column j is the lower pattern of A's column j merged with the
        // patterns of its etree children (minus j). Columns are sorted.
        let mut col_ptr = vec![0usize; n + 1];
        let mut row_idx: Vec<usize> = Vec::new();
        let mut children: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut pattern: Vec<usize> = Vec::new();
        for j in 0..n {
            pattern.clear();
            let old = perm[j];
            for &c in &cols[row_ptr[old]..row_ptr[old + 1]] {
                let i = old_to_new[c];
                if i > j {
                    pattern.push(i);
                }
            }
            for &ch in &children[j] {
                for &i in &row_idx[col_ptr[ch]..col_ptr[ch + 1]] {
                    if i != j {
                        pattern.push(i);
                    }
                }
            }
            pattern.sort_unstable();
            pattern.dedup();
            if let Some(&parent) = pattern.first() {
                children[parent].push(j);
            }
            row_idx.extend_from_slice(&pattern);
            col_ptr[j + 1] = row_idx.len();
        }
        drop(children);
        let nnz = col_ptr[n];

        // Row lists of L: for each row i, the (column k, position p) pairs
        // with L[i,k] ≠ 0, in increasing k.
        let mut rcount = vec![0usize; n + 1];
        for &i in &row_idx {
            rcount[i + 1] += 1;
        }
        for i in 0..n {
            rcount[i + 1] += rcount[i];
        }
        let mut rfill = rcount.clone();
        let mut rlist = vec![(0usize, 0usize); nnz];
        for k in 0..n {
            for (p, &i) in row_idx
                .iter()
                .enumerate()
                .take(col_ptr[k + 1])
                .skip(col_ptr[k])
            {
                rlist[rfill[i]] = (k, p);
                rfill[i] += 1;
            }
        }

        let pivot_tol = PIVOT_TOL_BASE * matrix_scale.max(1.0);
        let mut lvals = vec![0.0f64; nnz];
        let mut diag = vec![0.0f64; n];
        let mut x = vec![0.0f64; n];
        for j in 0..n {
            // Scatter column j of P A Pᵀ (rows ≥ j) into the work vector.
            let old = perm[j];
            for idx in row_ptr[old]..row_ptr[old + 1] {
                let i = old_to_new[cols[idx]];
                if i >= j {
                    x[i] += vals[idx];
                }
            }
            // Left-looking update from every column k with L[j,k] ≠ 0.
            for &(k, p) in &rlist[rcount[j]..rcount[j + 1]] {
                let ljk = lvals[p];
                let t = ljk * diag[k];
                x[j] -= t * ljk;
                for q in p + 1..col_ptr[k + 1] {
                    x[row_idx[q]] -= lvals[q] * t;
                }
            }
            let d = x[j];
            x[j] = 0.0;
            if d.is_nan() || d <= pivot_tol || !d.is_finite() {
                return Err(FemError::SingularMatrix);
            }
            diag[j] = d;
            for q in col_ptr[j]..col_ptr[j + 1] {
                let i = row_idx[q];
                lvals[q] = x[i] / d;
                x[i] = 0.0;
            }
        }

        Ok(Self {
            n,
            perm,
            col_ptr,
            row_idx,
            vals: lvals,
            diag,
        })
    }

    /// Number of stored off-diagonal entries of `L`.
    pub fn nnz(&self) -> usize {
        self.vals.len()
    }

    /// Solve `A x = b`.
    pub fn solve(&self, b: &[f64]) -> Result<Vec<f64>, FemError> {
        let n = self.n;
        if b.len() != n {
            return Err(FemError::InvalidMesh);
        }
        let mut y: Vec<f64> = self.perm.iter().map(|&old| b[old]).collect();
        for j in 0..n {
            let yj = y[j];
            if yj != 0.0 {
                for q in self.col_ptr[j]..self.col_ptr[j + 1] {
                    y[self.row_idx[q]] -= self.vals[q] * yj;
                }
            }
        }
        for (yj, &d) in y.iter_mut().zip(&self.diag) {
            *yj /= d;
        }
        for j in (0..n).rev() {
            let mut s = y[j];
            for q in self.col_ptr[j]..self.col_ptr[j + 1] {
                s -= self.vals[q] * y[self.row_idx[q]];
            }
            y[j] = s;
        }
        let mut x = vec![0.0; n];
        for (new_idx, &old) in self.perm.iter().enumerate() {
            x[old] = y[new_idx];
        }
        Ok(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2D 5-point Laplacian + identity on an `m×m` grid (SPD).
    fn grid(m: usize) -> SparseMatrix {
        let n = m * m;
        let mut a = SparseMatrix::new(n);
        for r in 0..m {
            for c in 0..m {
                let i = r * m + c;
                a.add(i, i, 5.0);
                if c + 1 < m {
                    a.add(i, i + 1, -1.0);
                    a.add(i + 1, i, -1.0);
                }
                if r + 1 < m {
                    a.add(i, i + m, -1.0);
                    a.add(i + m, i, -1.0);
                }
            }
        }
        a.compress();
        a
    }

    #[test]
    fn sparse_ldlt_matches_matvec() {
        let a = grid(23);
        let n = a.n;
        let x_true: Vec<f64> = (0..n)
            .map(|i| ((i * 7919) % 101) as f64 / 13.0 - 3.0)
            .collect();
        let b = a.matvec(&x_true);
        let f = SparseLdlt::factor(&a).unwrap();
        let x = f.solve(&b).unwrap();
        let err = x
            .iter()
            .zip(&x_true)
            .fold(0.0f64, |m, (a, b)| m.max((a - b).abs()));
        assert!(err < 1e-10, "max error {err}");
        // Minimum degree keeps the factor far below the dense n²/2.
        assert!(f.nnz() < n * n / 10, "nnz {}", f.nnz());
    }

    #[test]
    fn sparse_ldlt_rejects_singular() {
        let mut a = SparseMatrix::new(3);
        for (i, j, v) in [
            (0, 0, 1.0),
            (0, 1, -1.0),
            (1, 0, -1.0),
            (1, 1, 1.0),
            (2, 2, 1.0),
        ] {
            a.add(i, j, v);
        }
        a.compress();
        assert!(SparseLdlt::factor(&a).is_err());
    }
}
