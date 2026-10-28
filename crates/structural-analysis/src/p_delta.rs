//! P-Delta (geometric nonlinearity) analysis for 3D frame models.
//!
//! Linear P-Delta accounts for the effect of axial forces on the lateral
//! stiffness without full geometric nonlinear iteration. The procedure is:
//!
//! 1. Solve the reference linear-static problem `K·u₀ = f` to obtain member
//!    axial forces `N`.
//! 2. Assemble the geometric stiffness matrix `K_g(N)` from the axial forces.
//! 3. Solve the modified system `(K + K_g)·u = f` for the P-Delta-corrected
//!    displacements.
//!
//! A compressive axial force (`N < 0`) reduces the lateral stiffness (the
//! familiar `P-Δ` softening), while tension increases it. The effect is
//! most pronounced in slender columns and tall buildings under gravity.
//!
//! # Limitations
//!
//! - Only beam/frame members contribute to `K_g`; shell and solid elements
//!   are rejected (they carry no geometric stiffness in this formulation).
//! - End releases are **not** condensed from `K_g` (consistent with the
//!   buckling analysis).
//! - The axial forces are taken from the **linear** solution; no iterative
//!   update of `K_g` is performed. For most civil-engineering applications
//!   this single-pass approach is sufficient and is the default in commercial
//!   software (midas gen, SAP2000) when "P-Delta" is selected.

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
