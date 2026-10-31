//! Rigid-link (master–slave) tests for `FrameModel3D`.
//!
//! Covers:
//! - Basic offset connection: slave displacement = rigid-body transform of master.
//! - Cantilever with rigid link: force at slave, check master response.
//! - Prepared-analysis path matches direct-solve path.
//! - Validation: duplicate slave, chained links, master == slave.

#![allow(non_snake_case)]

use structural_analysis::{
    Dof3D, FrameLoadCase3D, FrameModel3D, FrameSection3D,
};

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 1e-6, 2e-6, 3e-6).unwrap()
}

const REF: [f64; 3] = [0.0, 0.0, 1.0];

fn disp(result: &structural_analysis::FrameAnalysisResult3D, node: usize) -> [f64; 6] {
    [
        result.displacement(node, Dof3D::Ux).unwrap(),
        result.displacement(node, Dof3D::Uy).unwrap(),
        result.displacement(node, Dof3D::Uz).unwrap(),
        result.displacement(node, Dof3D::Rx).unwrap(),
        result.displacement(node, Dof3D::Ry).unwrap(),
        result.displacement(node, Dof3D::Rz).unwrap(),
    ]
}

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} (diff {}, tol {tol})", (a - b).abs());
}

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

#[test]
fn rigid_link_rejects_master_equals_slave() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    let err = m.add_rigid_link(n0, n0).unwrap_err();
    assert!(matches!(err, structural_analysis::FemError::InvalidModel(_)));
}

#[test]
fn rigid_link_rejects_duplicate_slave() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.add_member(n1, n2, section(), REF).unwrap();
    m.add_rigid_link(n0, n2).unwrap();
    let err = m.add_rigid_link(n1, n2).unwrap_err();
    assert!(matches!(err, structural_analysis::FemError::InvalidModel(_)));
}

#[test]
fn rigid_link_rejects_chained_link() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.add_member(n1, n2, section(), REF).unwrap();
    m.add_rigid_link(n0, n1).unwrap();
    let err = m.add_rigid_link(n1, n2).unwrap_err();
    assert!(matches!(err, structural_analysis::FemError::InvalidModel(_)));
}

#[test]
fn rigid_link_rejects_out_of_bounds_node() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    let err = m.add_rigid_link(0, 5).unwrap_err();
    assert!(matches!(err, structural_analysis::FemError::InvalidNode(_)));
}

// ---------------------------------------------------------------------------
// Basic offset connection
// ---------------------------------------------------------------------------

#[test]
fn offset_rigid_link_transmits_force_and_moment() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0, 0.5, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.fix_node(n0).unwrap();
    m.add_rigid_link(n1, n2).unwrap();
    m.add_nodal_load(n2, 0.0, 0.0, 1000.0, 0.0, 0.0, 0.0).unwrap();

    let solver = structural_analysis::FrameSolver3D::from_model(&m).unwrap();
    let result = solver.solve().unwrap();

    let u1 = disp(&result, n1);
    let u2 = disp(&result, n2);

    let h = 0.5_f64;
    approx(u2[0], u1[0] - h * u1[5], 1e-12);
    approx(u2[1], u1[1], 1e-12);
    approx(u2[2], u1[2] + h * u1[3], 1e-12);
    approx(u2[3], u1[3], 1e-12);
    approx(u2[4], u1[4], 1e-12);
    approx(u2[5], u1[5], 1e-12);
}

#[test]
fn rigid_link_3d_offset_constraint() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(3.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(3.0, 0.3, 0.4).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.fix_node(n0).unwrap();
    m.add_rigid_link(n1, n2).unwrap();
    m.add_nodal_load(n2, 500.0, 0.0, 800.0, 0.0, 0.0, 0.0).unwrap();

    let solver = structural_analysis::FrameSolver3D::from_model(&m).unwrap();
    let result = solver.solve().unwrap();

    let u1 = disp(&result, n1);
    let u2 = disp(&result, n2);

    let r = [0.0_f64, 0.3, 0.4];
    approx(u2[0], u1[0] + u1[4] * r[2] - u1[5] * r[1], 1e-12);
    approx(u2[1], u1[1] + u1[5] * r[0] - u1[3] * r[2], 1e-12);
    approx(u2[2], u1[2] + u1[3] * r[1] - u1[4] * r[0], 1e-12);
    approx(u2[3], u1[3], 1e-12);
    approx(u2[4], u1[4], 1e-12);
    approx(u2[5], u1[5], 1e-12);
}

// ---------------------------------------------------------------------------
// Comparison: rigid link vs. very stiff member
// ---------------------------------------------------------------------------

#[test]
fn rigid_link_matches_stiff_member_in_limit() {
    let L = 2.0_f64;
    let h = 0.5_f64;
    let Fz = 1000.0_f64;

    let mut ma = FrameModel3D::new();
    let a0 = ma.add_node(0.0, 0.0, 0.0).unwrap();
    let a1 = ma.add_node(L, 0.0, 0.0).unwrap();
    let a2 = ma.add_node(L, h, 0.0).unwrap();
    ma.add_member(a0, a1, section(), REF).unwrap();
    ma.fix_node(a0).unwrap();
    ma.add_rigid_link(a1, a2).unwrap();
    ma.add_nodal_load(a2, 0.0, 0.0, Fz, 0.0, 0.0, 0.0).unwrap();
    let ra = structural_analysis::FrameSolver3D::from_model(&ma).unwrap().solve().unwrap();
    let ua_tip = disp(&ra, a1);

    let stiff = FrameSection3D::new(200e12, 80e12, 1.0, 1.0, 1.0, 1.0).unwrap();
    let mut mb = FrameModel3D::new();
    let b0 = mb.add_node(0.0, 0.0, 0.0).unwrap();
    let b1 = mb.add_node(L, 0.0, 0.0).unwrap();
    let b2 = mb.add_node(L, h, 0.0).unwrap();
    mb.add_member(b0, b1, section(), REF).unwrap();
    mb.add_member(b1, b2, stiff, REF).unwrap();
    mb.fix_node(b0).unwrap();
    mb.add_nodal_load(b2, 0.0, 0.0, Fz, 0.0, 0.0, 0.0).unwrap();
    let rb = structural_analysis::FrameSolver3D::from_model(&mb).unwrap().solve().unwrap();
    let ub_tip = disp(&rb, b1);

    for d in 0..6 {
        approx(ua_tip[d], ub_tip[d], 1e-6);
    }
}

// ---------------------------------------------------------------------------
// Prepared analysis path
// ---------------------------------------------------------------------------

#[test]
fn prepared_analysis_matches_direct_solve_with_rigid_links() {
    let ref_col: [f64; 3] = [1.0, 0.0, 0.0];
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0, 0.0, 1.0).unwrap();
    let n3 = m.add_node(4.0, 0.0, 1.0).unwrap();
    let n4 = m.add_node(4.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.add_member(n2, n3, section(), REF).unwrap();
    m.add_member(n3, n4, section(), ref_col).unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n4).unwrap();
    m.add_rigid_link(n1, n2).unwrap();
    m.add_nodal_load(n2, 0.0, 0.0, 500.0, 0.0, 0.0, 0.0).unwrap();

    let direct = structural_analysis::FrameSolver3D::from_model(&m).unwrap().solve().unwrap();

    let prepared = m.prepare().unwrap();
    let mut case = FrameLoadCase3D::new("test");
    case.add_nodal_load(n2, Dof3D::Uz.index(), 500.0).unwrap();
    let prep_result = prepared.solve_case(&case).unwrap();

    for n in 0..m.n_nodes() {
        let ud = disp(&direct, n);
        let up = disp(&prep_result.result, n);
        for d in 0..6 {
            approx(ud[d], up[d], 1e-10);
        }
    }
}

// ---------------------------------------------------------------------------
// Rigid diaphragm: one master, two slaves
// ---------------------------------------------------------------------------

#[test]
fn rigid_diaphragm_one_master_two_slaves() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(3.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(6.0, 0.0, 0.0).unwrap();
    let n3 = m.add_node(3.0, 2.0, 0.0).unwrap();
    let n4 = m.add_node(3.0, -2.0, 0.0).unwrap();

    m.add_member(n0, n1, section(), REF).unwrap();
    m.add_member(n1, n2, section(), REF).unwrap();
    m.add_member(n3, n0, section(), REF).unwrap();
    m.add_member(n4, n2, section(), REF).unwrap();

    m.fix_node(n0).unwrap();
    m.fix_node(n2).unwrap();
    m.add_rigid_link(n1, n3).unwrap();
    m.add_rigid_link(n1, n4).unwrap();

    m.add_nodal_load(n3, 0.0, 0.0, 100.0, 0.0, 0.0, 0.0).unwrap();
    m.add_nodal_load(n4, 0.0, 0.0, 100.0, 0.0, 0.0, 0.0).unwrap();

    let solver = structural_analysis::FrameSolver3D::from_model(&m).unwrap();
    let result = solver.solve().unwrap();

    let u1 = disp(&result, n1);
    let u3 = disp(&result, n3);
    let u4 = disp(&result, n4);

    let r3 = [0.0_f64, 2.0, 0.0];
    let r4 = [0.0_f64, -2.0, 0.0];
    approx(u3[2], u1[2] + u1[3] * r3[1] - u1[4] * r3[0], 1e-12);
    approx(u4[2], u1[2] + u1[3] * r4[1] - u1[4] * r4[0], 1e-12);
    approx(u3[3], u1[3], 1e-12);
    approx(u4[3], u1[3], 1e-12);
}

// ---------------------------------------------------------------------------
// No rigid links: existing behavior unchanged
// ---------------------------------------------------------------------------

#[test]
fn no_rigid_links_uses_standard_path() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF).unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, 0.0, 1000.0, 0.0, 0.0, 0.0).unwrap();

    let solver = structural_analysis::FrameSolver3D::from_model(&m).unwrap();
    let result = solver.solve().unwrap();

    let L = 2.0_f64;
    let E = 200e9_f64;
    let Iz = 2e-6_f64;
    let F = 1000.0_f64;
    let expected_uz = F * L * L * L / (3.0 * E * Iz);
    let u1 = disp(&result, n1);
    approx(u1[2], expected_uz, 1e-6 * expected_uz.abs());
}
