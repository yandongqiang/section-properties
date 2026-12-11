//! Small result statistics used by the analysis summary and the GUI's
//! result display (moved from the app's `display.rs`; unchanged).

/// Translational displacement magnitude `|u| = sqrt(ux² + uy² + uz²)`.
///
/// Rotational DOFs are **not** included — they have different units and
/// combining them with translations would be physically meaningless.
///
/// Returns 0.0 for non-finite inputs (defensive).
pub fn displacement_magnitude(ux: f64, uy: f64, uz: f64) -> f64 {
    if !ux.is_finite() || !uy.is_finite() || !uz.is_finite() {
        return 0.0;
    }
    (ux * ux + uy * uy + uz * uz).sqrt()
}

/// Compute per-node translational displacement magnitudes from a flat
/// displacement vector (6 DOFs per node: ux, uy, uz, rx, ry, rz).
///
/// Only the first 3 components (translations) are used.
pub fn displacement_magnitudes(displacements: &[f64], n_nodes: usize) -> Vec<f64> {
    (0..n_nodes)
        .map(|i| {
            let base = i * 6;
            if base + 2 >= displacements.len() {
                return 0.0;
            }
            displacement_magnitude(
                displacements[base],
                displacements[base + 1],
                displacements[base + 2],
            )
        })
        .collect()
}

/// Maximum absolute value in a slice, or 0.0 if empty / all non-finite.
pub fn max_abs(values: &[f64]) -> f64 {
    values
        .iter()
        .filter(|v| v.is_finite())
        .map(|v| v.abs())
        .fold(0.0_f64, f64::max)
}
