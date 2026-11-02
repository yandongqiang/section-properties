//! P44: Inclined (skew) support tests for the 3-D frame solver.
//!
//! Verifies that the coordinate-rotation approach produces correct
//! constraints, matches the global-axis case at 0°/90°, and preserves
//! equilibrium.

#![allow(non_snake_case)]

use structural_analysis::{Dof3D, FrameModel3D, FrameSection3D};

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
}

const L: f64 = 1.0;

/// Build a cantilever (left end fixed) with an inclined support at the right
/// end constraining local Ux′ = 0, plus a vertical tip load.
fn model_with_inclined(angle_deg: f64) -> (FrameModel3D, usize, usize) {
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1, section(), [0.0, 1.0, 0.0]).unwrap();
    model.fix_node(n0).unwrap();
    model
        .add_inclined_support(
            n1,
            angle_deg,
            [true, false, true, true, true, true],
            [None; 6],
        )
        .unwrap();
    model.add_nodal_load(n1, 0.0, -1e3, 0.0, 0.0, 0.0, 0.0).unwrap();
    (model, n0, n1)
}

#[test]
fn inclined_support_solves_and_constrains_local_dof() {
    let (model, _n0, n1) = model_with_inclined(45.0);
    let result = model.solve().expect("solve should succeed");

    let ux = result.displacement(n1, Dof3D::Ux).unwrap();
    let uy = result.displacement(n1, Dof3D::Uy).unwrap();
    let uz = result.displacement(n1, Dof3D::Uz).unwrap();

    let theta = 45f64.to_radians();
    let ux_local = theta.cos() * ux + theta.sin() * uy;
    assert!(
        ux_local.abs() < 1e-10,
        "local Ux' should be ~0, got {ux_local:.6e} (ux={ux:.6e}, uy={uy:.6e})"
    );
    assert!(uz.abs() < 1e-10, "Uz should be 0 for planar problem");
}

#[test]
fn inclined_support_at_0deg_matches_global_ux_constraint() {
    let (model_inclined, _, n1) = model_with_inclined(0.0);
    let r_inclined = model_inclined.solve().unwrap();

    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1b = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1b, section(), [0.0, 1.0, 0.0]).unwrap();
    model.fix_node(n0).unwrap();
    model.fix_dof(n1b, Dof3D::Ux, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Uz, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Rx, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Ry, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Rz, 0.0).unwrap();
    model.add_nodal_load(n1b, 0.0, -1e3, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r_ref = model.solve().unwrap();

    for dof in Dof3D::ALL {
        let a = r_inclined.displacement(n1, dof).unwrap();
        let b = r_ref.displacement(n1b, dof).unwrap();
        assert!(
            (a - b).abs() < 1e-10 * (1.0 + a.abs() + b.abs()),
            "displacement {dof:?}: inclined={a:.6e}, global={b:.6e}"
        );
    }
}

#[test]
fn inclined_support_at_90deg_matches_global_uy_constraint() {
    let (model_inclined, _, n1) = model_with_inclined(90.0);
    let r_inclined = model_inclined.solve().unwrap();

    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1b = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1b, section(), [0.0, 1.0, 0.0]).unwrap();
    model.fix_node(n0).unwrap();
    model.fix_dof(n1b, Dof3D::Uy, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Uz, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Rx, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Ry, 0.0).unwrap();
    model.fix_dof(n1b, Dof3D::Rz, 0.0).unwrap();
    model.add_nodal_load(n1b, 0.0, -1e3, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r_ref = model.solve().unwrap();

    for dof in Dof3D::ALL {
        let a = r_inclined.displacement(n1, dof).unwrap();
        let b = r_ref.displacement(n1b, dof).unwrap();
        assert!(
            (a - b).abs() < 1e-10 * (1.0 + a.abs() + b.abs()),
            "displacement {dof:?}: inclined={a:.6e}, global={b:.6e}"
        );
    }
}

#[test]
fn inclined_support_reactions_sum_to_zero() {
    let (model, n0, n1) = model_with_inclined(30.0);
    let result = model.solve().unwrap();

    let mut sum_fx = 0.0;
    let mut sum_fy = 0.0;
    let mut sum_fz = 0.0;
    for &node in &[n0, n1] {
        sum_fx += result.reaction(node, Dof3D::Ux).unwrap_or(0.0);
        sum_fy += result.reaction(node, Dof3D::Uy).unwrap_or(0.0);
        sum_fz += result.reaction(node, Dof3D::Uz).unwrap_or(0.0);
    }
    assert!(sum_fx.abs() < 1e-6, "ΣFx = {sum_fx:.6e} (applied Fx = 0)");
    assert!(
        (sum_fy - 1e3).abs() < 1e-6,
        "ΣFy should balance applied Fy=-1000, got ΣFy={sum_fy:.6e}"
    );
    assert!(sum_fz.abs() < 1e-6, "ΣFz = {sum_fz:.6e}");
}

#[test]
fn inclined_support_rejects_duplicate() {
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1, section(), [0.0, 1.0, 0.0]).unwrap();
    model.fix_node(n0).unwrap();
    model
        .add_inclined_support(n1, 45.0, [true, false, false, false, false, false], [None; 6])
        .unwrap();
    let err = model
        .add_inclined_support(n1, 30.0, [false, true, false, false, false, false], [None; 6])
        .unwrap_err();
    assert!(err.to_string().contains("already has an inclined support"));
}

#[test]
fn inclined_support_rejects_no_constrained_dofs() {
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1, section(), [0.0, 1.0, 0.0]).unwrap();
    let err = model
        .add_inclined_support(n1, 45.0, [false; 6], [None; 6])
        .unwrap_err();
    assert!(err.to_string().contains("constrains no DOFs"));
}

#[test]
fn model_without_inclined_supports_is_unchanged() {
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(L, 0.0, 0.0).unwrap();
    model.add_member(n0, n1, section(), [0.0, 1.0, 0.0]).unwrap();
    model.fix_node(n0).unwrap();
    model.fix_dof(n1, Dof3D::Uy, 0.0).unwrap();
    model.fix_dof(n1, Dof3D::Uz, 0.0).unwrap();
    model.fix_dof(n1, Dof3D::Rx, 0.0).unwrap();
    model.fix_dof(n1, Dof3D::Ry, 0.0).unwrap();
    model.fix_dof(n1, Dof3D::Rz, 0.0).unwrap();
    model.add_nodal_load(n1, 1e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let result = model.solve().unwrap();
    let ux = result.displacement(n1, Dof3D::Ux).unwrap();
    let expected = 1e3 * L / (200e9 * 1e-3);
    assert!(
        (ux - expected).abs() < 1e-10 * (1.0 + expected.abs()),
        "axial displacement: got {ux:.6e}, expected {expected:.6e}"
    );
}
