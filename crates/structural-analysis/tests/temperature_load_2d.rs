//! 2D frame temperature load tests — mirrors the Phase 136 3D tests.

#![allow(non_snake_case)]

use section_properties::material::Material;
use structural_analysis::{
    BeamSection, Dof, FrameModel, LoadCase, LoadCombination, MemberHandle, NodeHandle,
};

const E: f64 = 200e9;
const A: f64 = 1e-3;
const I: f64 = 2e-5;
const ALPHA: f64 = 1.2e-5;

fn thermal_steel() -> Material {
    Material::new(E, 0.3, 7850.0, "Steel").with_thermal_expansion(ALPHA)
}

fn section() -> BeamSection {
    BeamSection::new(A, I)
}

fn cantilever(l: f64) -> (FrameModel, NodeHandle, NodeHandle, MemberHandle) {
    let mut frame = FrameModel::new();
    let a = frame.add_node(0.0, 0.0).unwrap();
    let b = frame.add_node(l, 0.0).unwrap();
    let m = frame.add_member(a, b, thermal_steel(), section()).unwrap();
    frame.fix(a).unwrap();
    (frame, a, b, m)
}

fn fixed_beam(l: f64) -> (FrameModel, NodeHandle, NodeHandle, MemberHandle) {
    let mut frame = FrameModel::new();
    let a = frame.add_node(0.0, 0.0).unwrap();
    let b = frame.add_node(l, 0.0).unwrap();
    let m = frame.add_member(a, b, thermal_steel(), section()).unwrap();
    frame.fix(a).unwrap();
    frame.fix(b).unwrap();
    (frame, a, b, m)
}

// -----------------------------------------------------------------------
// Axial temperature (uniform ΔT)
// -----------------------------------------------------------------------

#[test]
fn temperature_axial_fully_restrained_compression() {
    let (frame, a, b, m) = fixed_beam(1.0);
    let n_th = E * A * ALPHA * 10.0;

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 10.0, 0.0).unwrap();
    let r = frame.solve_case(&case).unwrap();

    let f = r.member_end_forces(m).unwrap();
    assert!(
        (f[0] + n_th).abs() < 1e-6 * n_th,
        "f[0]: got {}, expected {}",
        f[0],
        -n_th
    );
    assert!(
        (f[3] - n_th).abs() < 1e-6 * n_th,
        "f[3]: got {}, expected {}",
        f[3],
        n_th
    );

    assert!((r.reaction(a, Dof::Ux).unwrap() - n_th).abs() < 1e-6 * n_th);
    assert!((r.reaction(b, Dof::Ux).unwrap() + n_th).abs() < 1e-6 * n_th);
}

#[test]
fn temperature_axial_cantilever_free_expansion() {
    let l = 1.0_f64;
    let (frame, _a, b, m) = cantilever(l);
    let ux_expected = ALPHA * 10.0 * l;

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 10.0, 0.0).unwrap();
    let r = frame.solve_case(&case).unwrap();

    let ux = r.displacement(b, Dof::Ux).unwrap();
    assert!(
        (ux - ux_expected).abs() < 1e-12,
        "ux: got {ux}, expected {ux_expected}"
    );

    let f = r.member_end_forces(m).unwrap();
    assert!(f[0].abs() < 1e-6, "no axial force, got f[0] = {}", f[0]);
    assert!(f[3].abs() < 1e-6, "no axial force, got f[3] = {}", f[3]);
}

#[test]
fn temperature_axial_zero_alpha_no_effect() {
    let mut frame = FrameModel::new();
    let a = frame.add_node(0.0, 0.0).unwrap();
    let b = frame.add_node(1.0, 0.0).unwrap();
    let m = frame
        .add_member(a, b, Material::new(E, 0.3, 7850.0, "Steel"), section())
        .unwrap();
    frame.fix(a).unwrap();
    frame.fix(b).unwrap();

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 100.0, 50.0).unwrap();
    let r = frame.solve_case(&case).unwrap();

    let f = r.member_end_forces(m).unwrap();
    for (i, v) in f.iter().enumerate() {
        assert!(v.abs() < 1e-6, "f[{i}] should be zero with α=0, got {v}");
    }
}

// -----------------------------------------------------------------------
// Temperature gradient (dT/dy)
// -----------------------------------------------------------------------

#[test]
fn temperature_gradient_cantilever_bends_freely() {
    let l = 1.0_f64;
    let grad = 100.0_f64;
    let kappa = ALPHA * grad;
    let (frame, a, b, m) = cantilever(l);

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 0.0, grad).unwrap();
    let r = frame.solve_case(&case).unwrap();

    let vy = r.displacement(b, Dof::Uy).unwrap();
    assert!(
        (vy - 0.5 * kappa * l * l).abs() < 1e-12,
        "vy: got {vy}, expected {}",
        0.5 * kappa * l * l
    );

    let theta = r.displacement(b, Dof::Rz).unwrap();
    assert!(
        (theta - kappa * l).abs() < 1e-12,
        "theta: got {theta}, expected {}",
        kappa * l
    );

    assert!(
        r.reaction(a, Dof::Uy).unwrap().abs() < 1e-6,
        "no shear reaction"
    );
    assert!(
        r.reaction(a, Dof::Rz).unwrap().abs() < 1e-6,
        "no moment reaction"
    );
}

#[test]
fn temperature_gradient_fully_restrained_moment() {
    let grad = 100.0_f64;
    let m_th = E * I * ALPHA * grad;
    let (frame, _a, _b, m) = fixed_beam(1.0);

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 0.0, grad).unwrap();
    let r = frame.solve_case(&case).unwrap();

    let f = r.member_end_forces(m).unwrap();
    assert!(
        (f[2] + m_th).abs() < 1e-6 * m_th,
        "Mz(i): got {}, expected {}",
        f[2],
        -m_th
    );
    assert!(
        (f[5] - m_th).abs() < 1e-6 * m_th,
        "Mz(j): got {}, expected {}",
        f[5],
        m_th
    );
    assert!(f[0].abs() < 1e-6, "no axial force expected, got {}", f[0]);
}

// -----------------------------------------------------------------------
// LoadCombination scaling
// -----------------------------------------------------------------------

#[test]
fn temperature_in_load_combination_scales() {
    let (frame, _a, b, m) = cantilever(1.0);
    let ux_expected = 1.4 * ALPHA * 10.0 * 1.0;

    let mut case = LoadCase::new("temp");
    case.member_temperature(m, 10.0, 0.0).unwrap();

    let mut combo = LoadCombination::new("1.4T");
    combo.add_case(&case, 1.4).unwrap();
    let r = frame.solve_combination(&combo).unwrap();

    let ux = r.displacement(b, Dof::Ux).unwrap();
    assert!(
        (ux - ux_expected).abs() < 1e-12,
        "ux: got {ux}, expected {ux_expected}"
    );
}

#[test]
fn temperature_combination_two_cases_superpose() {
    let (frame, _a, b, m) = cantilever(1.0);
    let factor_a = 1.2;
    let factor_b = 0.8;
    let total_dt = factor_a * 10.0 + factor_b * 5.0;
    let ux_expected = ALPHA * total_dt * 1.0;

    let mut case_a = LoadCase::new("temp_a");
    case_a.member_temperature(m, 10.0, 0.0).unwrap();

    let mut case_b = LoadCase::new("temp_b");
    case_b.member_temperature(m, 5.0, 0.0).unwrap();

    let mut combo = LoadCombination::new("combo");
    combo.add_case(&case_a, factor_a).unwrap();
    combo.add_case(&case_b, factor_b).unwrap();
    let r = frame.solve_combination(&combo).unwrap();

    let ux = r.displacement(b, Dof::Ux).unwrap();
    assert!(
        (ux - ux_expected).abs() < 1e-12,
        "ux: got {ux}, expected {ux_expected}"
    );
}

// -----------------------------------------------------------------------
// Validation
// -----------------------------------------------------------------------

#[test]
fn temperature_validation_rejects_non_finite() {
    let (_frame, _a, _b, m) = cantilever(1.0);
    let mut case = LoadCase::new("temp");
    assert!(case.member_temperature(m, f64::NAN, 0.0).is_err());
    assert!(case.member_temperature(m, 0.0, f64::INFINITY).is_err());
    assert!(case.member_temperature(m, f64::NEG_INFINITY, 0.0).is_err());
    assert!(case.member_temperature(m, 10.0, 0.0).is_ok());
}

#[test]
fn temperature_zero_load_produces_zero_displacement() {
    let (frame, _a, b, m) = fixed_beam(1.0);
    let mut case = LoadCase::new("zero");
    case.member_temperature(m, 0.0, 0.0).unwrap();
    let r = frame.solve_case(&case).unwrap();
    assert!(r.displacement(b, Dof::Ux).unwrap().abs() < 1e-15);
    assert!(r.displacement(b, Dof::Uy).unwrap().abs() < 1e-15);
    assert!(r.displacement(b, Dof::Rz).unwrap().abs() < 1e-15);
}
