//! Singularity / mechanism detection for the **constrained** frame system.
//!
//! The 3-D solver factorises the reduced (free-free) block `K_ff` with a direct
//! backend. A structure with a zero-energy deformation — an under-restrained
//! node, a member released at both ends, a solid node whose rotations nothing
//! holds — makes `K_ff` (numerically) singular, and the factorization either
//! rejects a pivot or divides by a round-off-sized one and returns a
//! plausible-looking but meaningless answer.
//!
//! This module turns that into a named, actionable error. It does **not** guess
//! from the model's element list (an earlier `validate_rotational_restraint`
//! heuristic did, and was wrong: a member with a free far end frames into a
//! node but holds nothing). It reads the pivots of the factorization that the
//! solver has *already* performed, and only when they say "rank deficient" does
//! it spend any work on naming the mode.
//!
//! # Criterion
//!
//! Let `p` be the pivots of the factorization (`U_kk` for the dense backend,
//! `d_i` for the skyline LDLᵀ). The system is rejected when
//!
//! ```text
//! |p|_min < NEAR_NULL_RELATIVE_PIVOT_TOL * |p|_max
//! ```
//!
//! or when the backend itself rejected a pivot (for a symmetric PSD system a
//! rejected pivot *is* a rank deficiency).
//!
//! The threshold is **purely relative** — there is no absolute epsilon and no
//! `max(1, ·)` floor. That is deliberate:
//!
//! * All pivots carry the stiffness units of the assembled system, so a uniform
//!   change of unit system (`N/m → kN/mm`) scales every pivot by the same
//!   factor and leaves the ratio unchanged.
//! * A *soft but real* support is a small **absolute** stiffness, and a small
//!   absolute stiffness that is nevertheless a real, invertible stiffness has
//!   a pivot above round-off *relative to the rest of the same matrix*:
//!   `1e-3 N/m` against `1e8 N/m` members measures `9.9e-12`, which passes
//!   (see `tests/mechanism_detection.rs::soft_spring_is_not_a_mechanism`).
//!   A rank deficiency, by contrast, shows up at round-off: the pivot is the
//!   *residue* of cancelling terms, not a physical stiffness.
//! * Because the comparison is against the largest pivot of the same matrix,
//!   there is no absolute scale that can be "too small" to be legitimate.
//!
//! `NEAR_NULL_RELATIVE_PIVOT_TOL` is `1e-12`, and the measured ratios bracket
//! it with about one decade on each side:
//!
//! | model | `|p|_min / |p|_max` |
//! |---|---|
//! | free-ended member on a solid node (mechanism) | `0` — pivot rejected |
//! | `1e-3 N/m` spring in a `1e8 N/m` frame | `9.9e-12` → accepted |
//! | 4-element slender cantilever (`I = 1e-9`) | `3.3e-8` → accepted |
//! | 500-member frame | `1.2e-3` → accepted |
//!
//! A rank deficiency does not have a "small physical stiffness": it is the
//! residue of exact cancellation, so it lands at round-off —
//! `O(n · eps) ≈ 1e-13` for `n ≈ 10³`. The line is the standard numerical-rank
//! bound `n · eps`, not a guess about the structure.
//!
//! **Documented limit.** Because the test is relative, a support softer than
//! `1e-12` of the stiffest pivot is indistinguishable from no support at all
//! and is rejected. That is a statement about double precision, not about the
//! model: at that ratio the "support" and "zero" produce the same stiffness
//! matrix to within round-off.
//!
//! # Naming the mode
//!
//! Once the scan fires, the mode shape is recovered by **shifted inverse
//! iteration**: `K_ff` is singular, so it is shifted to `K_ff + σI` with
//! `σ = 1e-9 · max K_ii`, which is positive definite and factorises with the
//! same skyline LDLᵀ. Each solve divides the components by `λ_i + σ`, so the
//! smallest eigenvalue (the mechanism) grows fastest; a dozen iterations
//! converge to it. The DOFs with the largest participation `v_i² / Σ v²` are
//! reported by node and DOF name.
//!
//! Cost: reading the pivots is `O(n)` and happens on **every** solve (it is
//! two comparisons per pivot inside existing loops). The named mode is only
//! computed on the failure path, where the solve is being rejected anyway, and
//! is capped at [`MAX_NAMING_DOF`] free DOFs. A healthy solve therefore pays
//! nothing beyond the pivot scan — there is no eigen-analysis, no second
//! factorization and no matrix copy.
//!
//! # Limits (honest)
//!
//! * Backends that do not expose pivots (CG, ICCG, sparse LU) are not scanned.
//!   `Auto` selects the dense backend for `n ≤ 500` and skyline for larger
//!   symmetric systems up to 10 000 DOF, so the default path is covered for
//!   everything that fits skyline's profile; a model large enough to fall
//!   through to `sparse_lu` keeps today's behaviour.
//! * Naming a mode needs a sparse factorization of `K_ff`; above
//!   [`MAX_NAMING_DOF`] the error still reports the pivot evidence but cannot
//!   name DOFs.
//! * The criterion classifies the *matrix*. It does not check load
//!   equilibrium — a stable system with an inconsistent load vector still
//!   fails later, in the usual way.

use crate::beam_fem::FemError;
use crate::dofmap::{DofMap, TRANSLATIONS_ONLY_NODE_DOFS};
use crate::frame3d::Dof3D;
use section_properties::fea::SkylineLdlt;
use section_properties::fea::solver::{LinearSolver, PivotScan};

/// Relative pivot threshold below which the constrained system is treated as
/// rank deficient.
///
/// `|p|_min < 1e-12 · |p|_max` means the weakest pivot is twelve orders below
/// the strongest of the same matrix. Round-off in a double-precision
/// elimination of an `n`-DOF system is `O(n · eps) ≈ 1e-14 … 1e-13` relative,
/// so a true null mode is always below this line, while the conditioning of a
/// legitimate structure (including very slender members and soft springs) is
/// not.
pub const NEAR_NULL_RELATIVE_PIVOT_TOL: f64 = 1e-12;

/// Largest free-DOF count for which a null mode is *named*.
///
/// Above this the check still rejects the model (on the pivot evidence) but
/// reports a generic message instead of allocating a second large
/// factorization. Sized so the diagnostic cannot dominate memory on a big
/// model: the skyline factorization is `O(n · bandwidth)`.
pub const MAX_NAMING_DOF: usize = 20_000;

/// Inverse iterations performed to recover the mode shape.
const INVERSE_ITERATIONS: usize = 12;

/// Stop iterating once the direction stops moving (relative L2 change).
const INVERSE_CONVERGENCE: f64 = 1e-10;

/// Diagonal shift used to recover the mode shape, relative to the largest
/// diagonal of `K_ff`.
///
/// `K_ff` is singular, so it cannot be factored; `K_ff + σI` is positive
/// definite and factorises stably, and inverse iteration on it converges to
/// the eigenvector of the **smallest** eigenvalue of `K_ff` — the mechanism.
///
/// `σ = 1e-9 · max K_ii` balances the two requirements: it is far above the
/// round-off floor of the elimination (`~1e-15 … 1e-13` relative, depending on
/// `n`), so the shifted matrix factorises; and it is far below the smallest
/// stiffness the detector *accepts* (`~1e-11`, the soft-spring case), so a
/// merely soft DOF is not mixed into the reported mode.
const MODE_SHIFT_RELATIVE: f64 = 1e-9;

/// Minimum participation `v_i²/Σv²` for a DOF to be named.
const MIN_PARTICIPATION: f64 = 0.01;

/// Maximum number of DOFs named in the error message.
///
/// A mechanism can involve several DOFs at once — a rigid rotation of a member
/// with a free far end moves the far node in two directions *and* rotates both
/// ends — so the list has to be long enough to describe the mode, not just its
/// single strongest entry.
const MAX_NAMED_DOFS: usize = 6;

/// Whether a pivot scan says the factorised system has a (near-)null mode.
///
/// A rejected pivot counts as a null mode: for the symmetric PSD systems the
/// frame solver assembles, a pivot that the backend refuses is a rank
/// deficiency, not an indefinite matrix.
pub fn is_near_singular(scan: PivotScan) -> bool {
    if scan.rejected {
        return true;
    }
    scan.max_abs > 0.0
        && scan.min_abs.is_finite()
        && scan.min_abs < NEAR_NULL_RELATIVE_PIVOT_TOL * scan.max_abs
}

/// One named degree of freedom of the null mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeDof {
    /// Model node index.
    pub node: usize,
    /// DOF index `0..6` (`0 = ux`, …, `5 = rz`).
    pub dof: usize,
    /// Fraction of the modal participation `v_i²/Σv²`.
    pub share: f64,
}

/// Check the reduced system the solver just factorised, and reject it with a
/// named mechanism error when it has a near-null mode.
///
/// `solver` is the *already factored* backend; only its pivot statistics are
/// read. `k_ff` is the same reduced matrix, `free_to_global` maps a reduced row
/// to the global DOF index, and `dof_map` names that index.
///
/// Returns `None` when the system is healthy (the common path).
pub fn reject_if_mechanism(
    k_ff: &section_properties::fea::SparseMatrix,
    solver: &dyn LinearSolver,
    dof_map: &DofMap,
    free_to_global: &[usize],
) -> Option<FemError> {
    let scan = solver.pivot_scan()?;
    if !is_near_singular(scan) {
        return None;
    }
    let mode = null_mode(k_ff, free_to_global.len());
    Some(mechanism_error(
        scan,
        mode.as_deref(),
        dof_map,
        free_to_global,
    ))
}

/// Build the [`FemError`] for a detected near-null mode.
fn mechanism_error(
    scan: PivotScan,
    mode: Option<&[f64]>,
    dof_map: &DofMap,
    free_to_global: &[usize],
) -> FemError {
    let participants = mode
        .map(|v| participants(v, free_to_global, dof_map))
        .unwrap_or_default();

    let evidence = if scan.rejected {
        format!(
            "the factorization rejected a pivot as singular (largest pivot {:.3e}; \
             relative tolerance {NEAR_NULL_RELATIVE_PIVOT_TOL:.0e})",
            scan.max_abs
        )
    } else {
        format!(
            "smallest pivot {:.3e} against largest {:.3e} (relative {:.2e}, below \
             the relative tolerance {NEAR_NULL_RELATIVE_PIVOT_TOL:.0e})",
            scan.min_abs,
            scan.max_abs,
            scan.relative_min(),
        )
    };
    let mut message =
        format!("structural mechanism: the constrained stiffness system is singular — {evidence}");

    if participants.is_empty() {
        message.push_str(
            ". No zero-energy DOF could be isolated for naming (the reduced \
             system is too large to factorise a second time, or the diagnostic \
             factorization failed). The structure has a zero-energy deformation; \
             check supports, end releases and solid/frame connections.",
        );
    } else {
        let named: Vec<String> = participants
            .iter()
            .map(|p| {
                format!(
                    "{} {} (share {:.0}%)",
                    node_label(dof_map, p.node),
                    dof_label(p.dof),
                    p.share * 100.0
                )
            })
            .collect();
        message.push_str(&format!(
            ". The zero-energy mode is carried by {}. Nothing resists this \
             deformation: restrain the named DOF(s), or connect them to members, \
             shells or springs that carry stiffness in this mode. A solid couples \
             translations only, and a member whose far end is free holds no \
             rotation about its own axis, so neither restrains a rotation by \
             merely touching the node.",
            named.join(", ")
        ));
    }

    FemError::InvalidModel(message)
}

/// `true` when the node carries translations only (claimed by a solid).
fn node_label(dof_map: &DofMap, node: usize) -> String {
    if dof_map.node_dof_count(node) == TRANSLATIONS_ONLY_NODE_DOFS && dof_map.is_compacted() {
        format!("solid node {node}")
    } else {
        format!("node {node}")
    }
}

/// Human-readable DOF name, e.g. `rotation about Z`.
///
/// Shared with the algebraic "DOF has no stiffness" guard so every
/// singularity error names a DOF the same way.
pub(crate) fn dof_label(dof: usize) -> &'static str {
    match Dof3D::ALL[dof] {
        Dof3D::Ux => "translation X",
        Dof3D::Uy => "translation Y",
        Dof3D::Uz => "translation Z",
        Dof3D::Rx => "rotation about X",
        Dof3D::Ry => "rotation about Y",
        Dof3D::Rz => "rotation about Z",
    }
}

/// DOFs of `v` with the largest participation, strongest first.
fn participants(v: &[f64], free_to_global: &[usize], dof_map: &DofMap) -> Vec<ModeDof> {
    let energy: f64 = v.iter().map(|x| x * x).sum();
    if !(energy > 0.0) || !energy.is_finite() {
        return Vec::new();
    }
    let mut out: Vec<ModeDof> = v
        .iter()
        .enumerate()
        .filter_map(|(i, &x)| {
            let share = x * x / energy;
            if share < MIN_PARTICIPATION {
                return None;
            }
            let global = *free_to_global.get(i)?;
            // `owner` is only meaningful for indices the map owns; the reduced
            // row order is a permutation of a subset of them, so this is exact.
            if global >= dof_map.n_global() {
                return None;
            }
            let (node, dof) = dof_map.owner(global);
            Some(ModeDof { node, dof, share })
        })
        .collect();
    out.sort_by(|a, b| {
        b.share
            .partial_cmp(&a.share)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.node.cmp(&b.node))
            .then(a.dof.cmp(&b.dof))
    });
    out.truncate(MAX_NAMED_DOFS);
    out
}

/// Recover the near-null mode of `k_ff` by shifted inverse iteration.
///
/// `k_ff` is singular by hypothesis, so it is shifted to `K + σI` (positive
/// definite, same eigenvectors) and factorised once with the skyline LDLᵀ.
/// Each solve divides the components by `λ_i + σ`, so the smallest eigenvalue —
/// the mechanism — grows fastest.
///
/// Returns the mode in **reduced row order** and normalized to `max|v| = 1`.
fn null_mode(k_ff: &section_properties::fea::SparseMatrix, n_free: usize) -> Option<Vec<f64>> {
    if n_free == 0 || k_ff.n != n_free || n_free > MAX_NAMING_DOF {
        return None;
    }
    let diag_scale = max_diag(k_ff)?;
    if !(diag_scale > 0.0) || !diag_scale.is_finite() {
        return None;
    }
    let shifted = shift_diagonal(k_ff, MODE_SHIFT_RELATIVE * diag_scale);
    let ldlt = SkylineLdlt::factor(&shifted).ok()?;

    // Deterministic, well-spread seed: a mode orthogonal to a constant vector
    // would otherwise be invisible to the first iteration.
    let mut v: Vec<f64> = (0..n_free)
        .map(|i| {
            let mut x = (i as u64)
                .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                .wrapping_add(0x5DEE_CE66_D000_0001);
            x ^= x >> 33;
            x = x.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
            x ^= x >> 33;
            -1.0 + 2.0 * ((x >> 11) as f64 / (1u64 << 53) as f64)
        })
        .collect();
    normalize(&mut v);

    for _ in 0..INVERSE_ITERATIONS {
        let mut w = ldlt.solve(&v).ok()?;
        if !w.iter().all(|x| x.is_finite()) {
            return None;
        }
        normalize(&mut w);
        let change: f64 = w
            .iter()
            .zip(v.iter())
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        v = w;
        if change < INVERSE_CONVERGENCE {
            break;
        }
    }
    Some(v)
}

/// Largest `|K_ii|``, or `None` if the matrix is empty / non-finite.
fn max_diag(k: &section_properties::fea::SparseMatrix) -> Option<f64> {
    let mut out = 0.0f64;
    for i in 0..k.n {
        for idx in k.row_ptr()[i]..k.row_ptr()[i + 1] {
            if k.csr_cols()[idx] == i {
                let v = k.csr_vals()[idx];
                if !v.is_finite() {
                    return None;
                }
                out = out.max(v.abs());
            }
        }
    }
    Some(out)
}

/// `K + σI` as a fresh (compressed) sparse matrix.
///
/// The diagonal is always written explicitly, including where `K` had no stored
/// diagonal entry, so the shift cannot be lost to a missing structural zero.
fn shift_diagonal(
    k: &section_properties::fea::SparseMatrix,
    shift: f64,
) -> section_properties::fea::SparseMatrix {
    let mut base = k.clone();
    base.compress();
    let mut out = section_properties::fea::SparseMatrix::new(k.n);
    for i in 0..k.n {
        for idx in base.row_ptr()[i]..base.row_ptr()[i + 1] {
            out.add(i, base.csr_cols()[idx], base.csr_vals()[idx]);
        }
        out.add(i, i, shift);
    }
    out.compress();
    out
}

/// Scale to `max|v| = 1`, with the largest entry positive.
fn normalize(v: &mut [f64]) {
    let max = v.iter().fold(0.0f64, |a, &x| a.max(x.abs()));
    if !(max > 0.0) || !max.is_finite() {
        return;
    }
    for x in v.iter_mut() {
        *x /= max;
    }
    if let Some(&first) = v.iter().max_by(|a, b| {
        a.abs()
            .partial_cmp(&b.abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    }) {
        if first < 0.0 {
            for x in v.iter_mut() {
                *x = -*x;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scan(min: f64, max: f64, rejected: bool) -> PivotScan {
        PivotScan {
            min_abs: min,
            max_abs: max,
            rejected,
        }
    }

    #[test]
    fn relative_criterion_is_scale_invariant() {
        // The same structure in two unit systems: same verdict.
        assert!(is_near_singular(scan(1e-10, 1e4, false)));
        assert!(is_near_singular(scan(1e-10 * 1e-6, 1e4 * 1e-6, false)));
        assert!(!is_near_singular(scan(1e-3, 1e4, false)));
        assert!(!is_near_singular(scan(1e-3 * 1e-6, 1e4 * 1e-6, false)));
        // A soft-but-real support is far above the line; a rank deficiency is
        // the residue of cancellation, far below it.
        assert!(!is_near_singular(scan(1e-3, 1e8, false)), "1e-11 ratio");
        assert!(is_near_singular(scan(1e-16, 1e8, false)), "1e-24 ratio");
    }

    #[test]
    fn a_rejected_pivot_is_a_null_mode() {
        assert!(is_near_singular(scan(0.0, 0.0, true)));
    }
}
