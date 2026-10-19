//! **Response-spectrum** analysis for 3-D frames (modal superposition).
//!
//! Runs a [modal analysis](crate::modal) and superposes the peak modal
//! responses for a given design spectrum and excitation direction.
//!
//! For each mode `i` with frequency `ω_i` and mass-normalised shape `φ_i`
//! (`φ_iᵀ M φ_i = 1`):
//!
//! ```text
//! Γ_i  = φ_iᵀ M r          modal participation factor (r = influence vector)
//! Sa_i = spectrum(T_i)     spectral (pseudo-)acceleration at period T_i = 1/f_i
//! Sd_i = Sa_i / ω_i²       spectral displacement
//! u_i  = Γ_i · Sd_i · φ_i  peak modal displacement vector
//! ```
//!
//! The peak modal displacement vectors are combined **mode by mode** into a
//! per-DOF magnitude with one of the standard modal-combination rules:
//!
//! - [`ModalCombination::Srss`] — square root of the sum of squares;
//! - [`ModalCombination::Cqc`] — complete quadratic combination with a damping
//!   ratio (Der Kiureghian correlation coefficient);
//! - [`ModalCombination::AbsoluteSum`] — sum of absolute values (upper bound).
//!
//! Modal effective masses `Γ_i²` and the participating-mass ratio are reported
//! so the adequacy of the mode count can be judged.
//!
//! ## Scope
//!
//! Linear modal superposition of a single spectrum in a single direction, with
//! the lumped mass model of [`crate::modal`].  No multi-component spectra, no
//! accidental torsion, no inelastic behaviour.

use crate::beam_fem::FemError;
use crate::frame3d::FrameModel3D;
use crate::modal::{self, ModalResult3D};

/// Excitation direction: a global axis or an explicit influence vector.
///
/// The influence vector `r` has a unit value on every DOF that moves rigidly
/// with the ground for that excitation: the translation component of each node
/// along the axis (rotations are zero).  An explicit [`ExcitationDirection::Vector`]
/// allows arbitrary influence vectors (e.g. a scaled or rotated direction).
#[derive(Debug, Clone)]
pub enum ExcitationDirection {
    /// Global X translation.
    X,
    /// Global Y translation.
    Y,
    /// Global Z translation.
    Z,
    /// An explicit influence vector of length `n_dof`.
    Vector(Vec<f64>),
}

impl ExcitationDirection {
    /// Build the length-`n_dof` influence vector for this direction.
    fn influence(&self, n_dof: usize) -> Result<Vec<f64>, FemError> {
        let mut r = vec![0.0_f64; n_dof];
        let set_axis = |axis: usize, r: &mut [f64]| {
            let mut d = axis;
            while d < n_dof {
                r[d] = 1.0;
                d += 6;
            }
        };
        match self {
            ExcitationDirection::X => set_axis(0, &mut r),
            ExcitationDirection::Y => set_axis(1, &mut r),
            ExcitationDirection::Z => set_axis(2, &mut r),
            ExcitationDirection::Vector(v) => {
                if v.len() != n_dof {
                    return Err(FemError::InvalidInput(format!(
                        "influence vector has length {} but the model has {n_dof} DOF",
                        v.len()
                    )));
                }
                r.copy_from_slice(v);
            }
        }
        Ok(r)
    }
}

/// Rules for combining peak modal responses.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ModalCombination {
    /// Square root of the sum of squares (SRSS).
    Srss,
    /// Complete quadratic combination (CQC) with the given damping ratio `ζ`
    /// (e.g. `0.05`).
    Cqc(f64),
    /// Sum of absolute values (upper bound, most conservative).
    AbsoluteSum,
}

/// A design response spectrum: spectral acceleration `Sa` (m/s²) at piecewise
/// linear period points (seconds).
#[derive(Debug, Clone)]
pub struct ResponseSpectrum {
    /// `(period [s], Sa [m/s²])` pairs, sorted by ascending period.
    points: Vec<(f64, f64)>,
}

impl ResponseSpectrum {
    /// Build a spectrum from `(period, Sa)` pairs.
    ///
    /// # Errors
    ///
    /// [`FemError::InvalidInput`] if there are no points, a non-finite value,
    /// or a negative period.
    pub fn new(points: Vec<(f64, f64)>) -> Result<Self, FemError> {
        if points.is_empty() {
            return Err(FemError::InvalidInput(
                "response spectrum must have at least one point".to_string(),
            ));
        }
        for &(t, sa) in &points {
            if !t.is_finite() || !sa.is_finite() {
                return Err(FemError::InvalidInput(format!(
                    "spectrum point ({t}, {sa}) must be finite"
                )));
            }
            if t < 0.0 {
                return Err(FemError::InvalidInput(format!(
                    "spectrum period must be non-negative, got {t}"
                )));
            }
        }
        let mut points = points;
        points.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        Ok(ResponseSpectrum { points })
    }

    /// A flat (constant-acceleration) spectrum, `Sa(T) = a` for all periods.
    pub fn flat(a: f64) -> Self {
        ResponseSpectrum {
            points: vec![(0.0, a)],
        }
    }

    /// Spectral acceleration at `period`, by linear interpolation; clamped to
    /// the end values outside the fitted range.
    pub fn acceleration(&self, period: f64) -> f64 {
        let p = period.max(0.0);
        let pts = &self.points;
        if pts.len() == 1 || p <= pts[0].0 {
            return pts[0].1;
        }
        let last = pts.len() - 1;
        if p >= pts[last].0 {
            return pts[last].1;
        }
        for w in pts.windows(2) {
            let (t0, s0) = w[0];
            let (t1, s1) = w[1];
            if p >= t0 && p <= t1 {
                if (t1 - t0).abs() <= f64::EPSILON {
                    return s1;
                }
                let f = (p - t0) / (t1 - t0);
                return s0 + f * (s1 - s0);
            }
        }
        pts[last].1
    }
}

/// Result of a response-spectrum analysis.
#[derive(Debug, Clone)]
pub struct ResponseSpectrumResult3D {
    /// Natural mode frequencies used (Hz), ascending.
    pub frequencies: Vec<f64>,
    /// Mode periods (s), parallel to `frequencies`.
    pub periods: Vec<f64>,
    /// Modal participation factor `Γ_i` per mode.
    pub participation_factors: Vec<f64>,
    /// Modal effective mass `Γ_i²` per mode.
    pub effective_masses: Vec<f64>,
    /// Spectral acceleration `Sa(T_i)` sampled for each mode.
    pub spectral_accelerations: Vec<f64>,
    /// Combined peak displacement magnitude per global DOF (`6·node + dof`).
    pub displacements: Vec<f64>,
    /// Total participating mass in the excitation direction (`Σ M r²`).
    pub total_mass: f64,
    /// Ratio of summed modal effective mass to `total_mass`.
    pub mass_participation_ratio: f64,
    /// Total number of DOF in the model.
    pub n_dof: usize,
}

impl ResponseSpectrumResult3D {
    /// Number of modes used.
    pub fn len(&self) -> usize {
        self.frequencies.len()
    }

    /// Whether no modes were used (never the case on success).
    pub fn is_empty(&self) -> bool {
        self.frequencies.is_empty()
    }

    /// Combined peak displacement component `dof` of `node`, or `None` if out
    /// of range.
    pub fn node_displacement(&self, node: usize, dof: usize) -> Option<f64> {
        self.displacements.get(node * 6 + dof).copied()
    }
}

/// Run a response-spectrum analysis of `model` under `spectrum` applied in
/// `direction`, superposing `n_modes` modes with `combination`.
///
/// # Errors
///
/// Propagates [`modal::solve_modal`] errors (empty
/// model, no mass, singular condensed system); [`FemError::InvalidInput`] for
/// `n_modes == 0`, a mismatched influence vector, an invalid spectrum, or a
/// non-positive CQC damping ratio.
pub fn solve_response_spectrum(
    model: &FrameModel3D,
    direction: &ExcitationDirection,
    spectrum: &ResponseSpectrum,
    combination: ModalCombination,
    n_modes: usize,
) -> Result<ResponseSpectrumResult3D, FemError> {
    if n_modes == 0 {
        return Err(FemError::InvalidInput(
            "n_modes must be at least 1".to_string(),
        ));
    }
    if let ModalCombination::Cqc(zeta) = combination {
        if !(zeta > 0.0) || !zeta.is_finite() {
            return Err(FemError::InvalidInput(format!(
                "CQC damping ratio must be positive and finite, got {zeta}"
            )));
        }
    }

    let modal: ModalResult3D = modal::solve_modal(model, n_modes)?;
    let n = modal.n_dof;
    let mass = modal::assemble_lumped_mass(model);
    let r = direction.influence(n)?;

    let total_mass: f64 = (0..n).map(|d| mass[d] * r[d] * r[d]).sum();
    if total_mass <= 0.0 {
        return Err(FemError::InvalidModel(
            "no mass in the excitation direction".to_string(),
        ));
    }

    let nm = modal.len();
    let mut participation = Vec::with_capacity(nm);
    let mut effective = Vec::with_capacity(nm);
    let mut sa_used = Vec::with_capacity(nm);
    let mut omega = Vec::with_capacity(nm);
    // Peak modal displacement vectors u_i.
    let mut modal_u: Vec<Vec<f64>> = Vec::with_capacity(nm);

    for i in 0..nm {
        let phi = &modal.mode_shapes[i];
        let f = modal.frequencies[i];
        let wi = 2.0 * std::f64::consts::PI * f;
        let gamma: f64 = (0..n).map(|d| mass[d] * phi[d] * r[d]).sum();
        let (sa, u) = if wi > 0.0 {
            let t = 1.0 / f;
            let sa = spectrum.acceleration(t);
            let sd = sa / (wi * wi);
            let u = phi.iter().map(|&p| gamma * sd * p).collect();
            (sa, u)
        } else {
            (0.0, vec![0.0_f64; n])
        };
        participation.push(gamma);
        effective.push(gamma * gamma);
        sa_used.push(sa);
        omega.push(wi);
        modal_u.push(u);
    }

    // Combine the peak modal responses.
    let mut displacements = vec![0.0_f64; n];
    match combination {
        ModalCombination::Srss => {
            for i in 0..nm {
                for d in 0..n {
                    displacements[d] += modal_u[i][d] * modal_u[i][d];
                }
            }
            for v in displacements.iter_mut() {
                *v = v.sqrt();
            }
        }
        ModalCombination::AbsoluteSum => {
            for i in 0..nm {
                for d in 0..n {
                    displacements[d] += modal_u[i][d].abs();
                }
            }
        }
        ModalCombination::Cqc(zeta) => {
            for d in 0..n {
                let mut acc = 0.0;
                for i in 0..nm {
                    for j in 0..nm {
                        let rho = cqc_correlation(omega[i], omega[j], zeta);
                        acc += rho * modal_u[i][d] * modal_u[j][d];
                    }
                }
                displacements[d] = acc.max(0.0).sqrt();
            }
        }
    }

    let sum_eff: f64 = effective.iter().sum();
    let mass_participation_ratio = if total_mass > 0.0 {
        sum_eff / total_mass
    } else {
        0.0
    };

    let periods = modal
        .frequencies
        .iter()
        .map(|&f| if f > 0.0 { 1.0 / f } else { f64::INFINITY })
        .collect();
    Ok(ResponseSpectrumResult3D {
        frequencies: modal.frequencies,
        periods,
        participation_factors: participation,
        effective_masses: effective,
        spectral_accelerations: sa_used,
        displacements,
        total_mass,
        mass_participation_ratio,
        n_dof: n,
    })
}

/// Der Kiureghian CQC correlation coefficient between modes with circular
/// frequencies `wi` and `wj` and damping ratio `zeta`.
fn cqc_correlation(wi: f64, wj: f64, zeta: f64) -> f64 {
    if wi <= 0.0 || wj <= 0.0 {
        return if (wi - wj).abs() <= 0.0 { 1.0 } else { 0.0 };
    }
    let r = wj / wi;
    if (r - 1.0).abs() < 1e-12 {
        return 1.0;
    }
    let num = 8.0 * zeta * zeta * (1.0 + r) * r.powf(1.5);
    let den = (1.0 - r * r).powi(2) + 4.0 * zeta * zeta * r * (1.0 + r).powi(2);
    num / den
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameSection3D};

    fn section(e: f64, g: f64, a: f64, iy: f64, iz: f64, j: f64) -> FrameSection3D {
        FrameSection3D::new(e, g, a, iy, iz, j).unwrap()
    }

    /// A cantilever along global X with a point mass `m` at the tip.
    fn cantilever_with_tip_mass(n: usize, l: f64, sec: FrameSection3D, m: f64) -> FrameModel3D {
        let mut model = FrameModel3D::new();
        for i in 0..=n {
            model.add_node(l * i as f64 / n as f64, 0.0, 0.0).unwrap();
        }
        for i in 0..n {
            model.add_member(i, i + 1, sec, [0.0, 1.0, 0.0]).unwrap();
        }
        model.fix_node(0).unwrap();
        for node in 0..=n {
            model.fix_dof(node, Dof3D::Rx, 0.0).unwrap();
        }
        model.add_nodal_mass(n, m).unwrap();
        model
    }

    #[test]
    fn spectrum_interpolates_and_clamps() {
        let s = ResponseSpectrum::new(vec![(0.0, 1.0), (1.0, 3.0), (2.0, 0.5)]).unwrap();
        assert!((s.acceleration(0.0) - 1.0).abs() < 1e-12);
        assert!((s.acceleration(0.5) - 2.0).abs() < 1e-12);
        assert!((s.acceleration(1.5) - 1.75).abs() < 1e-12);
        assert!((s.acceleration(5.0) - 0.5).abs() < 1e-12);
        assert!((s.acceleration(-1.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn single_mode_matches_static_pseudo_load() {
        // Cantilever, tip mass only ⇒ a single translational dynamic DOF per
        // axis.  With a flat spectrum Sa = a0, the peak tip displacement equals
        // the static deflection under the pseudo-load F = m·a0:
        //     u = a0 · m · L³ / (3 E I).
        let (l, e) = (2.0, 200.0e9);
        let (a_area, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let m = 1000.0;
        let n = 8;
        let model = cantilever_with_tip_mass(n, l, section(e, e / 2.6, a_area, i, i, j), m);

        let a0 = 5.0;
        let spectrum = ResponseSpectrum::flat(a0);
        let res = solve_response_spectrum(
            &model,
            &ExcitationDirection::Y,
            &spectrum,
            ModalCombination::Srss,
            3,
        )
        .unwrap();

        let expected = a0 * m * l.powi(3) / (3.0 * e * i);
        let uy = res.node_displacement(n, 1).unwrap();
        let rel = (uy - expected).abs() / expected;
        assert!(rel < 0.02, "uy {uy} vs expected {expected} (rel {rel})");

        // The participating mass in Y should be essentially complete.
        assert!(
            res.mass_participation_ratio > 0.99,
            "ratio {}",
            res.mass_participation_ratio
        );
    }

    #[test]
    fn z_direction_matches_y_direction_for_symmetric_section() {
        let (l, e) = (2.0, 200.0e9);
        let (a_area, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let m = 1000.0;
        let model = cantilever_with_tip_mass(8, l, section(e, e / 2.6, a_area, i, i, j), m);
        let spectrum = ResponseSpectrum::flat(5.0);

        let ry = solve_response_spectrum(
            &model,
            &ExcitationDirection::Y,
            &spectrum,
            ModalCombination::Srss,
            3,
        )
        .unwrap();
        let rz = solve_response_spectrum(
            &model,
            &ExcitationDirection::Z,
            &spectrum,
            ModalCombination::Srss,
            3,
        )
        .unwrap();

        let uy = ry.node_displacement(8, 1).unwrap();
        let uz = rz.node_displacement(8, 2).unwrap();
        assert!((uy - uz).abs() / uy < 1e-9, "uy {uy} vs uz {uz}");
    }

    #[test]
    fn cqc_equals_srss_for_a_single_mode() {
        let (l, e) = (2.0, 200.0e9);
        let (a_area, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let model = cantilever_with_tip_mass(8, l, section(e, e / 2.6, a_area, i, i, j), 1000.0);
        let spectrum = ResponseSpectrum::flat(5.0);

        let srss = solve_response_spectrum(
            &model,
            &ExcitationDirection::Y,
            &spectrum,
            ModalCombination::Srss,
            1,
        )
        .unwrap();
        let cqc = solve_response_spectrum(
            &model,
            &ExcitationDirection::Y,
            &spectrum,
            ModalCombination::Cqc(0.05),
            1,
        )
        .unwrap();
        for d in 0..srss.n_dof {
            let a = srss.displacements[d];
            let b = cqc.displacements[d];
            assert!(
                (a - b).abs() <= 1e-12 * (1.0 + a.abs()),
                "dof {d}: {a} vs {b}"
            );
        }
    }

    #[test]
    fn correlation_coefficient_bounds() {
        assert!((cqc_correlation(10.0, 10.0, 0.05) - 1.0).abs() < 1e-12);
        let rho = cqc_correlation(10.0, 30.0, 0.05);
        assert!((0.0..=1.0).contains(&rho), "rho {rho}");
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        // Empty spectrum.
        assert!(matches!(
            ResponseSpectrum::new(vec![]),
            Err(FemError::InvalidInput(_))
        ));
        // Non-positive CQC damping.
        let (l, e) = (2.0, 200.0e9);
        let (a_area, i, j) = (0.01, 1.0e-5, 2.0e-5);
        let model = cantilever_with_tip_mass(4, l, section(e, e / 2.6, a_area, i, i, j), 1000.0);
        let spectrum = ResponseSpectrum::flat(5.0);
        assert!(matches!(
            solve_response_spectrum(
                &model,
                &ExcitationDirection::Y,
                &spectrum,
                ModalCombination::Cqc(0.0),
                1
            ),
            Err(FemError::InvalidInput(_))
        ));
        // Mismatched influence vector length.
        assert!(matches!(
            solve_response_spectrum(
                &model,
                &ExcitationDirection::Vector(vec![1.0, 1.0]),
                &spectrum,
                ModalCombination::Srss,
                1
            ),
            Err(FemError::InvalidInput(_))
        ));
    }
}
