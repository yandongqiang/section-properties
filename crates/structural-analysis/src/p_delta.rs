//! P-Delta (geometric nonlinearity) analysis for 3D frame models.
//!
//! Two flavours are provided:
//!
//! * **Single-pass** ([`solve_p_delta`]) — solves `K·u₀ = f`, builds `K_g`
//!   from the linear axial forces, and re-solves `(K + K_g)·u = f` once.
//!   This is the default in commercial software (midas gen, SAP2000) when
//!   "P-Delta" is selected.
//!
//! * **Iterative** ([`solve_p_delta_iterative`]) — repeats the `K_g` update
//!   until the displacements converge, giving a tighter approximation to the
//!   true geometrically nonlinear solution.  This matches the "P-Delta
//!   (iterative)" / "nonlinear static" option in midas gen NX.
//!
//! # Limitations
//!
//! - Only beam/frame members contribute to `K_g`; shell and solid elements
//!   are rejected (they carry no geometric stiffness in this formulation).
//! - End releases are **not** condensed from `K_g` (consistent with the
//!   buckling analysis).

use crate::frame3d::{FrameAnalysisResult3D, FrameModel3D, FrameSolver3D};
use section_properties::fea::SparseMatrix;

/// Consistent 12×12 local geometric stiffness of a beam element carrying axial
/// force `n` (tension positive) over length `l`.
///
/// DOF order: `[ux_i, uy_i, uz_i, rx_i, ry_i, rz_i, ux_j, uy_j, uz_j, rx_j, ry_j, rz_j]`.
fn geometric_stiffness_local(n: f64, l: f64) -> [[f64; 12]; 12] {
    let mut kg = [[0.0_f64; 12]; 12];
    let f = n / (30.0 * l);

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

/// Assemble the global geometric stiffness matrix from member axial forces.
///
/// `axial[mi]` is the tension-positive axial force in member `mi`. Members
/// with zero axial force are skipped.
fn assemble_geometric_stiffness(
    model: &FrameModel3D,
    axial: &[f64],
) -> Result<SparseMatrix, crate::beam_fem::FemError> {
    let n = model.n_dof();
    let mut kg = SparseMatrix::new(n);

    for mi in 0..model.n_members() {
        let nax = axial[mi];
        if nax == 0.0 {
            continue;
        }
        let m = model.member(mi).expect("member index in range");
        let ni = m.node_i();
        let nj = m.node_j();
        let pi = model.node(ni).expect("node index in range").coords();
        let pj = model.node(nj).expect("node index in range").coords();
        let l = m.length(pi, pj);
        if l <= 0.0 {
            continue;
        }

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

        let kg_local = geometric_stiffness_local(nax, l);
        let t = m.transformation_matrix(pi, pj)?;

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
    kg.compress();
    Ok(kg)
}

/// Solve a 3D frame model with P-Delta (geometric stiffness) effects.
///
/// Performs a single-pass linear P-Delta analysis:
///
/// 1. Solves `K·u₀ = f` to obtain member axial forces.
/// 2. Builds the geometric stiffness `K_g` from those axial forces.
/// 3. Solves `(K + K_g)·u = f` for the corrected displacements.
///
/// The result is a standard [`FrameAnalysisResult3D`] with displacements,
/// reactions, and member forces that account for the P-Δ effect.
///
/// # Errors
///
/// [`FemError::InvalidModel`] if the model contains shell or solid elements
/// (geometric stiffness is only defined for beam members), or if the
/// modified stiffness `K + K_g` is singular (the structure is unstable
/// under the reference axial forces — a stability failure).
pub fn solve_p_delta(
    model: &FrameModel3D,
) -> Result<FrameAnalysisResult3D, crate::beam_fem::FemError> {
    if model.n_shells() > 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(format!(
            "P-Delta analysis does not support shell elements, but the model has {} shell(s)",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(format!(
            "P-Delta analysis does not support solid elements, but the model has {} solid(s)",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(
            "P-Delta analysis requires at least one member".to_string(),
        ));
    }

    let solver = FrameSolver3D::from_model(model)?;
    let reference = solver.solve()?;

    let mut axial = vec![0.0_f64; model.n_members()];
    for mi in 0..model.n_members() {
        let f = reference.member_end_forces(mi)?;
        axial[mi] = -f[0];
    }

    let kg = assemble_geometric_stiffness(model, &axial)?;
    solver.solve_with_geometric_stiffness(&kg)
}

// ---------------------------------------------------------------------------
// Iterative P-Delta (fixed-point iteration on K_g)
// ---------------------------------------------------------------------------

/// Input parameters for an iterative P-Delta (nonlinear static) analysis.
#[derive(Debug, Clone)]
pub struct PDeltaIterativeInput {
    /// Maximum number of iterations (≥ 1).  Default 20.
    pub max_iterations: usize,
    /// Relative displacement convergence tolerance.  Default 1e-6.
    ///
    /// Convergence is reached when `‖u_k − u_{k−1}‖ / ‖u_k‖ < tol`.
    pub tolerance: f64,
}

impl Default for PDeltaIterativeInput {
    fn default() -> Self {
        Self {
            max_iterations: 20,
            tolerance: 1e-6,
        }
    }
}

impl PDeltaIterativeInput {
    /// Create a new input with the given parameters.
    pub fn new(max_iterations: usize, tolerance: f64) -> Self {
        Self {
            max_iterations: max_iterations.max(1),
            tolerance: tolerance.max(0.0),
        }
    }
}

/// Result of an iterative P-Delta analysis.
#[derive(Debug, Clone)]
pub struct PDeltaIterativeResult {
    /// The converged (or best-effort) frame analysis result.
    pub result: FrameAnalysisResult3D,
    /// Number of iterations performed (0 = only the initial linear solve).
    pub iterations: usize,
    /// Whether the iteration converged within `max_iterations`.
    pub converged: bool,
    /// Convergence history: relative displacement residual at each iteration.
    /// Length = `iterations`.
    pub convergence_history: Vec<f64>,
}

/// Solve a 3D frame model with iterative P-Delta (geometric nonlinearity).
///
/// Performs a fixed-point iteration:
///
/// 1. Solve `K·u₀ = f` (initial linear static).
/// 2. For `k = 1, 2, …`:
///    - Extract member axial forces `N` from `u_{k−1}`.
///    - Assemble `K_g(N)`.
///    - Solve `(K + K_g)·u_k = f`.
///    - Check `‖u_k − u_{k−1}‖ / ‖u_k‖ < tol`.
/// 3. Return the converged result with iteration metadata.
///
/// Compared to [`solve_p_delta`] (single-pass), the iterative version updates
/// `K_g` from the P-Delta-corrected displacements rather than the linear
/// solution, giving a tighter approximation to the true geometrically
/// nonlinear response.
///
/// # Errors
///
/// [`FemError::InvalidModel`] if the model contains shell/solid elements or
/// has no members.  [`FemError::SingularMatrix`] if `K + K_g` becomes
/// singular at any iteration (the structure is unstable — a stability
/// failure, e.g. the axial load exceeds the buckling capacity).
pub fn solve_p_delta_iterative(
    model: &FrameModel3D,
    input: &PDeltaIterativeInput,
) -> Result<PDeltaIterativeResult, crate::beam_fem::FemError> {
    if model.n_shells() > 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(format!(
            "iterative P-Delta analysis does not support shell elements, but the model has {} shell(s)",
            model.n_shells()
        )));
    }
    if model.n_solids() > 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(format!(
            "iterative P-Delta analysis does not support solid elements, but the model has {} solid(s)",
            model.n_solids()
        )));
    }
    if model.n_members() == 0 {
        return Err(crate::beam_fem::FemError::InvalidModel(
            "iterative P-Delta analysis requires at least one member".to_string(),
        ));
    }

    let solver = FrameSolver3D::from_model(model)?;
    let n_members = model.n_members();

    // ── Initial linear solve ──
    let mut prev = solver.solve()?;
    let mut history: Vec<f64> = Vec::new();
    let mut converged = false;

    for k in 0..input.max_iterations {
        // Extract axial forces from the previous solution.
        let mut axial = vec![0.0_f64; n_members];
        for mi in 0..n_members {
            let f = prev.member_end_forces(mi)?;
            axial[mi] = -f[0];
        }

        // Assemble K_g and solve (K + K_g)·u = f.
        let kg = assemble_geometric_stiffness(model, &axial)?;
        let curr = solver.solve_with_geometric_stiffness(&kg)?;

        // Relative displacement residual.
        let diff: f64 = prev
            .displacements
            .iter()
            .zip(curr.displacements.iter())
            .map(|(a, b)| (b - a) * (b - a))
            .sum();
        let norm: f64 = curr.displacements.iter().map(|d| d * d).sum();
        let residual = if norm > 0.0 { diff.sqrt() / norm.sqrt() } else { 0.0 };
        history.push(residual);

        prev = curr;

        if residual < input.tolerance {
            converged = true;
            break;
        }
    }

    let iterations = history.len();
    Ok(PDeltaIterativeResult {
        result: prev,
        iterations,
        converged,
        convergence_history: history,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame3d::{Dof3D, FrameModel3D, FrameSection3D};

    const E: f64 = 200e9;
    const G: f64 = 80e9;
    const A: f64 = 1e-3;
    const IY: f64 = 2e-5;
    const IZ: f64 = 2e-5;
    const J: f64 = 4e-5;

    fn section() -> FrameSection3D {
        FrameSection3D::new(E, G, A, IY, IZ, J).unwrap()
    }

    /// A multi-element cantilever column fixed at the base.
    fn cantilever_column(n_elements: usize) -> (FrameModel3D, usize) {
        let h = 3.0;
        let dh = h / n_elements as f64;
        let mut model = FrameModel3D::new();
        let mut nodes = Vec::new();
        for i in 0..=n_elements {
            nodes.push(model.add_node(0.0, 0.0, dh * i as f64).unwrap());
        }
        model.fix_node(nodes[0]).unwrap();
        for i in 0..n_elements {
            model
                .add_member(nodes[i], nodes[i + 1], section(), [0.0, 1.0, 0.0])
                .unwrap();
        }
        (model, nodes[n_elements])
    }

    /// With no axial load the iterative P-Delta must converge in 1 iteration
    /// (K_g = 0).
    #[test]
    fn no_axial_load_converges_in_one_iteration() {
        let (mut model, tip) = cantilever_column(4);
        model.add_nodal_load(tip, 1e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

        let result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();
        assert!(result.converged);
        assert_eq!(result.iterations, 1);
    }

    /// The iterative result must match the single-pass result when there is
    /// no axial load (both reduce to the linear solution).
    #[test]
    fn iterative_matches_single_pass_without_axial_load() {
        let (mut model, tip) = cantilever_column(4);
        model.add_nodal_load(tip, 1e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

        let single = solve_p_delta(&model).unwrap();
        let iter_result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        for (a, b) in single
            .displacements
            .iter()
            .zip(iter_result.result.displacements.iter())
        {
            assert!((a - b).abs() < 1e-12 * (1.0 + a.abs()));
        }
    }

    /// A compressive axial load must increase lateral deflection, and the
    /// iterative result must be ≥ the single-pass result.
    #[test]
    fn compressive_load_iterative_amplifies_more_than_single_pass() {
        let (mut model, tip) = cantilever_column(10);
        model
            .add_nodal_load(tip, 1e3, 0.0, -50e3, 0.0, 0.0, 0.0)
            .unwrap();

        let linear = model.solve().unwrap();
        let single = solve_p_delta(&model).unwrap();
        let iter_result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        let ux_linear = linear.displacement(tip, Dof3D::Ux).unwrap();
        let ux_single = single.displacement(tip, Dof3D::Ux).unwrap();
        let ux_iter = iter_result.result.displacement(tip, Dof3D::Ux).unwrap();

        assert!(ux_single.abs() > ux_linear.abs(), "single-pass must amplify");
        assert!(
            ux_iter.abs() >= ux_single.abs() * 0.999,
            "iterative must amplify at least as much as single-pass"
        );
        assert!(iter_result.converged, "must converge for stable column");
    }

    /// The convergence history must be monotonically decreasing.
    #[test]
    fn convergence_history_is_monotonically_decreasing() {
        let (mut model, tip) = cantilever_column(8);
        model
            .add_nodal_load(tip, 1e3, 0.0, -30e3, 0.0, 0.0, 0.0)
            .unwrap();

        let result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        assert!(result.converged);
        assert!(result.convergence_history.len() >= 2);
        for i in 1..result.convergence_history.len() {
            assert!(
                result.convergence_history[i] <= result.convergence_history[i - 1] * 1.01,
                "residual must not increase (iter {}): {:.3e} vs {:.3e}",
                i,
                result.convergence_history[i],
                result.convergence_history[i - 1]
            );
        }
    }

    /// A tensile axial load must decrease lateral deflection.
    #[test]
    fn tensile_load_decreases_deflection() {
        let (mut model, tip) = cantilever_column(8);
        model
            .add_nodal_load(tip, 1e3, 0.0, 50e3, 0.0, 0.0, 0.0)
            .unwrap();

        let linear = model.solve().unwrap();
        let iter_result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        let ux_linear = linear.displacement(tip, Dof3D::Ux).unwrap();
        let ux_iter = iter_result.result.displacement(tip, Dof3D::Ux).unwrap();

        assert!(ux_iter.abs() < ux_linear.abs(), "tension must stiffen");
        assert!(iter_result.converged);
    }

    /// The iterative P-Delta must be at least as accurate as single-pass near
    /// the amplification regime (P = 0.5 P_cr → amplification = 2.0).
    ///
    /// For a pure column the axial force is independent of lateral
    /// displacement, so iterative and single-pass give the same result.  The
    /// test verifies `err_iter ≤ err_single` (not strict `<`).
    #[test]
    fn iterative_is_at_least_as_accurate_as_single_pass_near_amplification() {
        let h = 3.0_f64;
        let p_cr = std::f64::consts::PI * std::f64::consts::PI * E * IY / (4.0 * h * h);
        let p = 0.5 * p_cr;

        let (mut model, tip) = cantilever_column(10);
        model.add_nodal_load(tip, 1e3, 0.0, -p, 0.0, 0.0, 0.0).unwrap();

        let linear = model.solve().unwrap();
        let single = solve_p_delta(&model).unwrap();
        let iter_result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        let ux_linear = linear.displacement(tip, Dof3D::Ux).unwrap();
        let ux_single = single.displacement(tip, Dof3D::Ux).unwrap();
        let ux_iter = iter_result.result.displacement(tip, Dof3D::Ux).unwrap();

        // Both must amplify relative to linear.
        assert!(ux_single.abs() > ux_linear.abs());
        assert!(ux_iter.abs() > ux_linear.abs());

        // The theoretical amplification factor is 1/(1 - P/P_cr) = 2.0.
        let ux_theory = ux_linear * 2.0;
        let err_single = ((ux_single - ux_theory) / ux_theory).abs();
        let err_iter = ((ux_iter - ux_theory) / ux_theory).abs();

        assert!(
            err_iter <= err_single + 1e-10,
            "iterative error ({:.6}) must not exceed single-pass error ({:.6})",
            err_iter,
            err_single
        );
        assert!(iter_result.converged);
    }

    /// Shell models are rejected.
    #[test]
    fn iterative_rejects_shells() {
        let mut model = FrameModel3D::new();
        let a = model.add_node(0.0, 0.0, 0.0).unwrap();
        let b = model.add_node(1.0, 0.0, 0.0).unwrap();
        let c = model.add_node(1.0, 1.0, 0.0).unwrap();
        let d = model.add_node(0.0, 1.0, 0.0).unwrap();
        let mat = crate::shell::ShellMaterial::new(200e9, 0.3).unwrap();
        model.add_shell_quad4([a, b, c, d], mat, 0.01).unwrap();
        let err = solve_p_delta_iterative(&model, &PDeltaIterativeInput::default())
            .unwrap_err();
        assert!(err.to_string().contains("shell"));
    }

    /// A model with no members is rejected.
    #[test]
    fn iterative_rejects_no_members() {
        let mut model = FrameModel3D::new();
        model.add_node(0.0, 0.0, 0.0).unwrap();
        let err = solve_p_delta_iterative(&model, &PDeltaIterativeInput::default())
            .unwrap_err();
        assert!(err.to_string().contains("member"));
    }

    /// `PDeltaIterativeInput::new` clamps to valid values.
    #[test]
    fn input_clamps_to_valid_values() {
        let input = PDeltaIterativeInput::new(0, -1.0);
        assert_eq!(input.max_iterations, 1);
        assert_eq!(input.tolerance, 0.0);
    }

    /// The default input has sensible values.
    #[test]
    fn default_input_is_sensible() {
        let input = PDeltaIterativeInput::default();
        assert_eq!(input.max_iterations, 20);
        assert_eq!(input.tolerance, 1e-6);
    }

    /// A portal frame where the iterative P-Delta differs from single-pass.
    ///
    /// In a moment frame the lateral displacement changes the moment
    /// distribution and hence the column axial forces, so updating `K_g`
    /// each iteration gives a tighter result than the single-pass approach.
    #[test]
    fn portal_frame_iterative_differs_from_single_pass() {
        let h = 4.0;
        let w = 6.0;
        let mut model = FrameModel3D::new();
        let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = model.add_node(w, 0.0, 0.0).unwrap();
        let n2 = model.add_node(0.0, 0.0, h).unwrap();
        let n3 = model.add_node(w, 0.0, h).unwrap();
        model.fix_node(n0).unwrap();
        model.fix_node(n1).unwrap();
        // Columns.
        model.add_member(n0, n2, section(), [0.0, 1.0, 0.0]).unwrap();
        model.add_member(n1, n3, section(), [0.0, 1.0, 0.0]).unwrap();
        // Beam.
        model.add_member(n2, n3, section(), [0.0, 0.0, 1.0]).unwrap();

        // Heavy gravity on the beam nodes + lateral push.
        model
            .add_nodal_load(n2, 200e3, 0.0, -500e3, 0.0, 0.0, 0.0)
            .unwrap();
        model
            .add_nodal_load(n3, 200e3, 0.0, -500e3, 0.0, 0.0, 0.0)
            .unwrap();

        let single = solve_p_delta(&model).unwrap();
        let iter_result =
            solve_p_delta_iterative(&model, &PDeltaIterativeInput::default()).unwrap();

        // The iterative result must converge.
        assert!(iter_result.converged, "portal frame must converge");

        // The iterative displacement must differ from single-pass (the
        // axial forces update with displacement in a moment frame).
        let ux_single = single.displacement(n2, Dof3D::Ux).unwrap();
        let ux_iter = iter_result.result.displacement(n2, Dof3D::Ux).unwrap();
        let rel_diff = ((ux_iter - ux_single) / ux_single).abs();
        assert!(
            rel_diff > 1e-8,
            "iterative must differ from single-pass for a moment frame: \
             single={ux_single:.6e}, iter={ux_iter:.6e}, rel_diff={rel_diff:.2e}"
        );
    }
}
