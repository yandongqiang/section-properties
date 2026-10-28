//! Plate element distributed pressure load tests.

#![allow(non_snake_case)]

use structural_analysis::{PlateMaterial, PlateModel};

fn steel_plate() -> PlateMaterial {
    PlateMaterial::new(200e9, 0.3).unwrap()
}

fn square_plate(n: usize, a: f64, t: f64) -> PlateModel {
    let mut m = PlateModel::new();
    let h = a / n as f64;
    for j in 0..=n {
        for i in 0..=n {
            m.add_node(i as f64 * h, j as f64 * h).unwrap();
        }
    }
    for j in 0..n {
        for i in 0..n {
            m.add_quad4(
                [
                    j * (n + 1) + i,
                    j * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i,
                ],
                steel_plate(),
                t,
            )
            .unwrap();
        }
    }
    m
}

fn clamp_all_edges(m: &mut PlateModel, n: usize) {
    for i in 0..=n {
        let bottom = i;
        let top = n * (n + 1) + i;
        let left = i * (n + 1);
        let right = i * (n + 1) + n;
        m.fix(bottom, [true, true, true]).unwrap();
        m.fix(top, [true, true, true]).unwrap();
        m.fix(left, [true, true, true]).unwrap();
        m.fix(right, [true, true, true]).unwrap();
    }
}

fn simply_support_all_edges(m: &mut PlateModel, n: usize) {
    for i in 0..=n {
        let bottom = i;
        let top = n * (n + 1) + i;
        let left = i * (n + 1);
        let right = i * (n + 1) + n;
        m.fix(bottom, [true, true, false]).unwrap();
        m.fix(top, [true, true, false]).unwrap();
        m.fix(left, [true, false, true]).unwrap();
        m.fix(right, [true, false, true]).unwrap();
    }
}

// -----------------------------------------------------------------------
// Consistent nodal forces
// -----------------------------------------------------------------------

#[test]
fn single_element_uniform_pressure_consistent_loads() {
    let a = 1.0_f64;
    let q = 1000.0_f64;
    let area = a * a;
    let mut m = PlateModel::new();
    m.add_node(0.0, 0.0).unwrap();
    m.add_node(a, 0.0).unwrap();
    m.add_node(a, a).unwrap();
    m.add_node(0.0, a).unwrap();
    m.add_quad4([0, 1, 2, 3], steel_plate(), 0.01).unwrap();

    for n in 0..4 {
        m.fix(n, [true, true, true]).unwrap();
    }
    m.element_pressure(0, q).unwrap();

    let r = m.solve().unwrap();
    let f_per_node = q * area / 4.0;
    for n in 0..4 {
        let rxn = r.reaction(n).unwrap();
        assert!(
            (rxn[0] + f_per_node).abs() < 1e-9 * f_per_node,
            "node {n}: Rz = {}, expected {}",
            rxn[0],
            -f_per_node
        );
        assert!(
            rxn[1].abs() < 1e-9,
            "node {n}: Mx should be ~0, got {}",
            rxn[1]
        );
        assert!(
            rxn[2].abs() < 1e-9,
            "node {n}: My should be ~0, got {}",
            rxn[2]
        );
    }
}

#[test]
fn pressure_total_load_matches_q_times_area() {
    let n = 4;
    let a = 2.0_f64;
    let q = 5000.0_f64;
    let area = a * a;
    let mut m = square_plate(n, a, 0.02);
    clamp_all_edges(&mut m, n);
    for e in 0..m.n_elements() {
        m.element_pressure(e, q).unwrap();
    }
    let r = m.solve().unwrap();
    let total_rz = r.total_reaction()[0];
    let expected = -q * area;
    assert!(
        (total_rz - expected).abs() < 1e-6 * expected.abs(),
        "ΣRz = {}, expected {}",
        total_rz,
        expected
    );
    assert!(r.is_balanced(1e-10), "equilibrium not satisfied");
}

// -----------------------------------------------------------------------
// Deflection direction and magnitude
// -----------------------------------------------------------------------

#[test]
fn pressure_produces_positive_deflection() {
    let n = 8;
    let a = 1.0_f64;
    let q = 1000.0_f64;
    let mut m = square_plate(n, a, 0.01);
    simply_support_all_edges(&mut m, n);
    for e in 0..m.n_elements() {
        m.element_pressure(e, q).unwrap();
    }
    let r = m.solve().unwrap();
    let center = n / 2 * (n + 1) + n / 2;
    let w = r.deflection(center).unwrap();
    assert!(
        w > 0.0,
        "center deflection should be positive (downward +z), got {w}"
    );
}

#[test]
fn clamped_plate_deflection_matches_timoshenko() {
    let n = 16;
    let a = 1.0_f64;
    let t = 0.01_f64;
    let q = 1000.0_f64;
    let mat = steel_plate();
    let d = mat.flexural_rigidity(t);
    let w_ref = 0.00126 * q * a.powi(4) / d;

    let mut m = square_plate(n, a, t);
    clamp_all_edges(&mut m, n);
    for e in 0..m.n_elements() {
        m.element_pressure(e, q).unwrap();
    }
    let r = m.solve().unwrap();
    let center = n / 2 * (n + 1) + n / 2;
    let w = r.deflection(center).unwrap();
    let err = ((w - w_ref) / w_ref).abs();
    assert!(
        err < 0.05,
        "w = {}, ref = {}, rel err = {:.3}%",
        w,
        w_ref,
        err * 100.0
    );
}

// -----------------------------------------------------------------------
// No pressure → no deflection
// -----------------------------------------------------------------------

#[test]
fn no_pressure_no_deflection() {
    let n = 4;
    let mut m = square_plate(n, 1.0, 0.01);
    clamp_all_edges(&mut m, n);
    let r = m.solve().unwrap();
    for i in 0..m.n_nodes() {
        let d = r.displacement(i).unwrap();
        assert!(d[0].abs() < 1e-15, "node {i}: w = {}", d[0]);
        assert!(d[1].abs() < 1e-15, "node {i}: φx = {}", d[1]);
        assert!(d[2].abs() < 1e-15, "node {i}: φy = {}", d[2]);
    }
}

// -----------------------------------------------------------------------
// Validation
// -----------------------------------------------------------------------

#[test]
fn pressure_validation_rejects_non_finite() {
    let mut m = PlateModel::new();
    m.add_node(0.0, 0.0).unwrap();
    m.add_node(1.0, 0.0).unwrap();
    m.add_node(1.0, 1.0).unwrap();
    m.add_node(0.0, 1.0).unwrap();
    m.add_quad4([0, 1, 2, 3], steel_plate(), 0.01).unwrap();
    assert!(m.element_pressure(0, f64::NAN).is_err());
    assert!(m.element_pressure(0, f64::INFINITY).is_err());
    assert!(m.element_pressure(0, 1000.0).is_ok());
}

#[test]
fn pressure_validation_rejects_bad_element() {
    let mut m = PlateModel::new();
    m.add_node(0.0, 0.0).unwrap();
    m.add_node(1.0, 0.0).unwrap();
    m.add_node(1.0, 1.0).unwrap();
    m.add_node(0.0, 1.0).unwrap();
    m.add_quad4([0, 1, 2, 3], steel_plate(), 0.01).unwrap();
    assert!(m.element_pressure(99, 1000.0).is_err());
    assert!(m.element_pressure(0, 1000.0).is_ok());
}

// -----------------------------------------------------------------------
// Pressure accumulates on repeated calls
// -----------------------------------------------------------------------

#[test]
fn pressure_accumulates_on_repeated_calls() {
    let a = 1.0_f64;
    let q1 = 300.0_f64;
    let q2 = 700.0_f64;
    let area = a * a;
    let mut m = PlateModel::new();
    m.add_node(0.0, 0.0).unwrap();
    m.add_node(a, 0.0).unwrap();
    m.add_node(a, a).unwrap();
    m.add_node(0.0, a).unwrap();
    m.add_quad4([0, 1, 2, 3], steel_plate(), 0.01).unwrap();
    for n in 0..4 {
        m.fix(n, [true, true, true]).unwrap();
    }
    m.element_pressure(0, q1).unwrap();
    m.element_pressure(0, q2).unwrap();
    let r = m.solve().unwrap();
    let f_per_node = (q1 + q2) * area / 4.0;
    let rxn = r.reaction(0).unwrap();
    assert!(
        (rxn[0] + f_per_node).abs() < 1e-9 * f_per_node,
        "Rz = {}, expected {}",
        rxn[0],
        -f_per_node
    );
}
