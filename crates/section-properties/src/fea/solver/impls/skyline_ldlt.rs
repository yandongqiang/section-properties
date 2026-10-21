//! Skyline (profile) LDL^T factorization solver — unified `LinearSolver`
//! backend.
//!
//! This backend is a thin adapter over the mature, tested
//! [`crate::fea::SkylineLdlt`] implementation (RCM-ordered profile LDL^T).
//! Delegating keeps a **single** skyline factorization in the codebase: the
//! registry backend and the direct `SkylineLdlt` API now share the same
//! numerical implementation.
//!
//! SPD only: the skyline LDL^T requires a symmetric positive-definite matrix.
//! Symmetry is checked here; a non-positive pivot is reported by the
//! underlying factorization as a singular/near-singular error.
use crate::fea::SparseMatrix;
use crate::fea::solver::{LinearSolver, PivotScan, SolverCapabilities, SolverError};

/// Skyline LDL^T factorization solver
pub struct SkylineLdltSolver {
    inner: Option<crate::fea::SkylineLdlt>,
    n: usize,
    scan: Option<PivotScan>,
}

impl SkylineLdltSolver {
    pub fn new() -> Self {
        Self {
            inner: None,
            n: 0,
            scan: None,
        }
    }
}

impl Default for SkylineLdltSolver {
    fn default() -> Self {
        Self::new()
    }
}

impl LinearSolver for SkylineLdltSolver {
    fn name(&self) -> &'static str {
        "skyline_ldlt"
    }

    fn capabilities(&self) -> SolverCapabilities {
        SolverCapabilities::skyline_ldlt()
    }

    fn factor(&mut self, matrix: &SparseMatrix) -> Result<(), SolverError> {
        // A new factorization invalidates any previous one, even if this call
        // fails: a failed factor() must never leave a stale factorization that
        // a subsequent solve() could use.
        self.inner = None;
        self.n = 0;
        self.scan = None;

        let n = matrix.n;
        if n == 0 {
            return Err(SolverError::invalid_input("Empty matrix"));
        }

        // Skyline LDL^T requires a symmetric matrix.
        if !matrix.is_symmetric(1e-12) {
            return Err(SolverError::not_symmetric());
        }

        let ldlt = match crate::fea::SkylineLdlt::factor(matrix) {
            Ok(ldlt) => ldlt,
            Err(e) => {
                // The factorization rejected a pivot: for a symmetric system
                // that is a rank deficiency, so record it as a zero smallest
                // pivot. The caller uses the scan to name the mechanism.
                self.scan = Some(PivotScan {
                    min_abs: 0.0,
                    max_abs: 0.0,
                    rejected: true,
                });
                let message = e.to_string();
                // Preserve the "singular / not SPD" contract for callers that
                // distinguish it from a generic factorisation failure.
                return Err(match e {
                    crate::fea::FemError::SingularMatrix => SolverError::singular(message),
                    _ => SolverError::factorization_failed(message),
                });
            }
        };

        self.scan = Some(pivot_scan(ldlt.pivots()));
        self.inner = Some(ldlt);
        self.n = n;
        Ok(())
    }

    fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, SolverError> {
        let ldlt = self
            .inner
            .as_ref()
            .ok_or_else(SolverError::not_factorized)?;

        if rhs.len() != self.n {
            return Err(SolverError::dimension_mismatch(self.n, rhs.len()));
        }
        for (i, &val) in rhs.iter().enumerate() {
            if !val.is_finite() {
                return Err(SolverError::non_finite(i));
            }
        }

        ldlt.solve(rhs)
            .map_err(|e| SolverError::solve_failed(e.to_string()))
    }

    fn pivot_scan(&self) -> Option<PivotScan> {
        self.scan
    }
}

/// Smallest / largest `|pivot|` of a factorization's diagonal.
fn pivot_scan(pivots: &[f64]) -> PivotScan {
    let mut min_abs = f64::INFINITY;
    let mut max_abs = 0.0f64;
    for &d in pivots {
        let a = d.abs();
        min_abs = min_abs.min(a);
        max_abs = max_abs.max(a);
    }
    PivotScan {
        min_abs: if min_abs.is_finite() { min_abs } else { 0.0 },
        max_abs,
        rejected: false,
    }
}
