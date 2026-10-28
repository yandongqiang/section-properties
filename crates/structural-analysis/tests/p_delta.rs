//! P-Delta (geometric stiffness) analysis tests.

#![allow(non_snake_case)]

use structural_analysis::{Dof3D, FrameModel3D, FrameSection3D};

const E: f64 = 200e9;
const G: f64 = 80e9;
const A: f64 = 1e-3;
const IY: f64 = 2e-5;
const IZ: f64 = 2e-5;
const J: f64 = 4e-5;

fn section() -> FrameSection3D {
    FrameSection3D::new(E, G, A, IY, IZ, J).unwrap()
}

fn column(l: f64) -> (FrameModel3D, usize, usize) {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(0.0, 0.0, l).unwrap();
    m.add_member(n0, n1, section(), [0.0, 1.0, 0.0]).unwrap();
    m.fix_node(n0).unwrap();
    (m, n0, n1)
}

fn multi_element_column(n: usize, l: f64) -> (FrameModel3D, usize, usize) {
    let mut m = FrameModel3D::new();
    let h = l / n as f64;
    let mut nodes = Vec::new();
    for i in 0..=n {
        nodes.push(m.add_node(0.0, 0.0, i as f64 * h).unwrap());
    }
    for i in 0..n {
        m.add_member(nodes[i], nodes[i + 1], section(), [0.0, 1.0, 0.0])
            .unwrap();
    }
    m.fix_node(nodes[0]).unwrap();
    (m, nodes[0], nodes[n])
}

// -----------------------------------------------------------------------
// No axial load → P-Delta equals linear
// -----------------------------------------------------------------------

#[test]
fn no_axial_load_p_delta_equals_linear() {
    let (mut m, _, n1) = column(3.0);
    m.add_nodal_load(n1, 10e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let linear = m.solve().unwrap();
    let p_delta = m.solve_p_delta().unwrap();

    let ux_linear = linear.displacement(n1, Dof3D::Ux).unwrap();
    let ux_pdelta = p_delta.displacement(n1, Dof3D::Ux).unwrap();
    assert!(
        (ux_linear - ux_pdelta).abs() < 1e-12 * ux_linear.abs().max(1e-15),
        "ux: linear={ux_linear}, p_delta={ux_pdelta}"
    );
}

// -----------------------------------------------------------------------
// Compressive load increases lateral deflection
// -----------------------------------------------------------------------

#[test]
fn compressive_load_increases_deflection() {
    let (mut m, _, n1) = column(3.0);
    m.add_nodal_load(n1, 10e3, 0.0, -100e3, 0.0, 0.0, 0.0)
        .unwrap();

    let linear = m.solve().unwrap();
    let p_delta = m.solve_p_delta().unwrap();

    let ux_linear = linear.displacement(n1, Dof3D::Ux).unwrap();
    let ux_pdelta = p_delta.displacement(n1, Dof3D::Ux).unwrap();

    assert!(
        ux_linear.abs() > 1e-6,
        "linear deflection should be non-zero"
    );
    assert!(
        ux_pdelta.abs() > ux_linear.abs(),
        "P-Delta should increase deflection: linear={ux_linear}, p_delta={ux_pdelta}"
    );
}

#[test]
fn compressive_p_delta_matches_amplification_factor() {
    let l = 3.0_f64;
    let p = 200e3_f64;
    let f_lat = 10e3_f64;

    let p_cr = std::f64::consts::PI * std::f64::consts::PI * E * IY / (4.0 * l * l);
    let amplification = 1.0 / (1.0 - p / p_cr);

    let (mut m, _, n1) = multi_element_column(10, l);
    m.add_nodal_load(n1, f_lat, 0.0, -p, 0.0, 0.0, 0.0).unwrap();

    let linear = m.solve().unwrap();
    let p_delta = m.solve_p_delta().unwrap();

    let ux_linear = linear.displacement(n1, Dof3D::Ux).unwrap();
    let ux_pdelta = p_delta.displacement(n1, Dof3D::Ux).unwrap();
    let ux_amplified = ux_linear * amplification;

    let rel_err = ((ux_pdelta - ux_amplified) / ux_amplified).abs();
    assert!(
        rel_err < 0.10,
        "rel err = {:.3}%, p_delta={ux_pdelta}, amplified={ux_amplified}, p_cr={p_cr}",
        rel_err * 100.0
    );
}

// -----------------------------------------------------------------------
// Tensile load decreases lateral deflection
// -----------------------------------------------------------------------

#[test]
fn tensile_load_decreases_deflection() {
    let (mut m, _, n1) = column(3.0);
    m.add_nodal_load(n1, 10e3, 0.0, 100e3, 0.0, 0.0, 0.0)
        .unwrap();

    let linear = m.solve().unwrap();
    let p_delta = m.solve_p_delta().unwrap();

    let ux_linear = linear.displacement(n1, Dof3D::Ux).unwrap();
    let ux_pdelta = p_delta.displacement(n1, Dof3D::Ux).unwrap();

    assert!(
        ux_linear.abs() > 1e-6,
        "linear deflection should be non-zero"
    );
    assert!(
        ux_pdelta.abs() < ux_linear.abs(),
        "P-Delta should decrease deflection: linear={ux_linear}, p_delta={ux_pdelta}"
    );
}

// -----------------------------------------------------------------------
// Equilibrium
// -----------------------------------------------------------------------

#[test]
fn p_delta_reactions_balance_applied_loads() {
    let (mut m, n0, n1) = multi_element_column(5, 3.0);
    let px = 15e3_f64;
    let pz = -200e3_f64;
    m.add_nodal_load(n1, px, 0.0, pz, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve_p_delta().unwrap();

    let rx0 = r.reaction(n0, Dof3D::Ux).unwrap();
    let rz0 = r.reaction(n0, Dof3D::Uz).unwrap();
    let rx1 = r.reaction(n1, Dof3D::Ux).unwrap();
    let rz1 = r.reaction(n1, Dof3D::Uz).unwrap();

    assert!(
        (rx0 + rx1 + px).abs() < 1e-6 * px.abs(),
        "ΣFx: {} + {} + {} = {}",
        rx0,
        rx1,
        px,
        rx0 + rx1 + px
    );
    assert!(
        (rz0 + rz1 + pz).abs() < 1e-6 * pz.abs(),
        "ΣFz: {} + {} + {} = {}",
        rz0,
        rz1,
        pz,
        rz0 + rz1 + pz
    );
}

// -----------------------------------------------------------------------
// Validation
// -----------------------------------------------------------------------

#[test]
fn p_delta_rejects_shells() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(1.0, 1.0, 0.0).unwrap();
    let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
    m.add_shell_quad4(
        [n0, n1, n2, n3],
        structural_analysis::ShellMaterial::new(200e9, 0.3).unwrap(),
        0.01,
    )
    .unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n1).unwrap();
    m.fix_node(n2).unwrap();
    m.fix_node(n3).unwrap();
    assert!(m.solve_p_delta().is_err());
}

#[test]
fn p_delta_rejects_no_members() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    m.fix_node(n0).unwrap();
    assert!(m.solve_p_delta().is_err());
}

// -----------------------------------------------------------------------
// P-Delta with no lateral load → zero lateral deflection
// -----------------------------------------------------------------------

#[test]
fn pure_axial_load_no_lateral_deflection() {
    let (mut m, _, n1) = multi_element_column(5, 3.0);
    m.add_nodal_load(n1, 0.0, 0.0, -100e3, 0.0, 0.0, 0.0)
        .unwrap();

    let r = m.solve_p_delta().unwrap();
    let ux = r.displacement(n1, Dof3D::Ux).unwrap();
    let uy = r.displacement(n1, Dof3D::Uy).unwrap();
    assert!(ux.abs() < 1e-9, "ux should be zero, got {ux}");
    assert!(uy.abs() < 1e-9, "uy should be zero, got {uy}");
}
