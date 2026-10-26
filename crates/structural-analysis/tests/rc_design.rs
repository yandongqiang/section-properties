//! Reinforced-concrete member design tests (ACI 318, SI).
//!
//! Small 3-D frames produce known end forces; the checks are compared against
//! hand calculations.

#![allow(non_snake_case)]

use structural_analysis::{
    ConcreteMaterial, Dof3D, FemError, FrameModel3D, FrameSection3D, RcDesignCode,
    RcMemberDesignSpec, RcSection, RebarMaterial, check_rc_members,
};

const E_SECTION: f64 = 200e9;
const G_SECTION: f64 = 80e9;
const FC: f64 = 30e6;
const FYR: f64 = 420e6;
const ESR: f64 = 200e9;

fn frame_section() -> FrameSection3D {
    FrameSection3D::new(E_SECTION, G_SECTION, 0.02, 2e-4, 1e-4, 1e-4).unwrap()
}

fn rc_section() -> RcSection {
    // b=0.3, h=0.5, d=0.44, d'=0.06, As=1500 mm², no comp steel, 2xAv legs.
    RcSection::new(0.3, 0.5, 0.44, 0.06, 1500e-6, 0.0, 142e-6, 0.2).unwrap()
}

fn spec(member_idx: usize) -> RcMemberDesignSpec {
    RcMemberDesignSpec {
        member_idx,
        concrete: ConcreteMaterial::new(FC).unwrap(),
        rebar: RebarMaterial::new(FYR, ESR).unwrap(),
        section: rc_section(),
        moment_axis: Dof3D::Rz,
        code: RcDesignCode::Aci318,
    }
}

// --- reference (hand) ACI computations -------------------------------------

fn beta1(fc: f64) -> f64 {
    let m = fc / 1e6;
    if m <= 28.0 {
        0.85
    } else {
        (0.85 - 0.05 * (m - 28.0) / 7.0).max(0.65)
    }
}

fn expected_flexural_phi_mn() -> f64 {
    let (b, d, as_t) = (0.3, 0.44, 1500e-6);
    let a = as_t * FYR / (0.85 * FC * b);
    let mn = as_t * FYR * (d - a / 2.0);
    let c = a / beta1(FC);
    let eps_t = 0.003 * (d - c) / c;
    let eps_ty = FYR / ESR;
    let phi = if eps_t >= 0.005 {
        0.90
    } else {
        0.65 + 0.25 * (eps_t - eps_ty) / (0.005 - eps_ty)
    };
    phi * mn
}

fn expected_shear_phi_vn() -> f64 {
    let (b, d, av, s) = (0.3, 0.44, 142e-6, 0.2);
    let vc = 0.17 * (FC / 1e6).sqrt() * (b * 1000.0) * (d * 1000.0);
    let vs = (av * FYR * d / s).min(0.66 * (FC / 1e6).sqrt() * (b * 1000.0) * (d * 1000.0));
    0.75 * (vc + vs)
}

fn expected_phi_pn_max() -> f64 {
    let (b, h, ast) = (0.3, 0.5, 1500e-6);
    let p0 = 0.85 * FC * (b * h - ast) + FYR * ast;
    0.65 * 0.80 * p0
}

// --- tests ------------------------------------------------------------------

#[test]
fn rc_flexural_strength() {
    let l = 4.0;
    let q = 2.0e4; // tip load in local y -> Mz = q·L at the base
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_rc_members(&m, &r, &[spec(0)]).unwrap();
    let c = &rep.checks[0];

    let expected = expected_flexural_phi_mn();
    assert!(
        (expected - 226_133.0).abs() < 300.0,
        "hand value drifted: {expected}"
    );
    assert!(
        (c.phi_mn - expected).abs() < 1e-9 * expected,
        "phi_mn: got {}, expected {}",
        c.phi_mn,
        expected
    );
    assert!((c.m - q * l).abs() < 1e-6 * q * l);
    assert!((c.flexure_ratio - (q * l) / expected).abs() < 1e-12);
    assert!(c.passed);
}

#[test]
fn rc_shear_strength() {
    let l = 0.5; // short -> low moment, high shear
    let q = 2.0e5;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_rc_members(&m, &r, &[spec(0)]).unwrap();
    let c = &rep.checks[0];

    let expected = expected_shear_phi_vn();
    assert!((c.phi_vn - expected).abs() < 1e-9 * expected, "phi_vn");
    assert!((c.v - q).abs() < 1e-6 * q);
    assert!((c.shear_ratio - q / expected).abs() < 1e-12);
    assert!(!c.passed, "shear should govern and fail");
    assert_eq!(c.governing_ratio, c.shear_ratio);
}

#[test]
fn rc_max_axial_tied_column() {
    let l = 3.0;
    let p = 1.0e6; // compression
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_rc_members(&m, &r, &[spec(0)]).unwrap();
    let c = &rep.checks[0];

    let expected = expected_phi_pn_max();
    assert!((c.phi_pn_max - expected).abs() < 1e-9 * expected);
    assert!((c.n_compression - p).abs() < 1e-6 * p);
    assert!((c.axial_ratio - p / expected).abs() < 1e-12);
    assert_eq!(c.governing_ratio, c.axial_ratio);
    assert!(c.passed);
}

#[test]
fn rc_combined_compression_and_bending() {
    let l = 2.0;
    let p = 1.0e6;
    let q = 1.0e4;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, -p, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_rc_members(&m, &r, &[spec(0)]).unwrap();
    let c = &rep.checks[0];

    let expected = c.n_compression / c.phi_pn_max + c.m / c.phi_mn;
    assert!(
        (c.interaction_ratio - expected).abs() < 1e-12,
        "got {}, expected {}",
        c.interaction_ratio,
        expected
    );
    assert_eq!(c.governing_ratio, c.interaction_ratio);
    assert!(c.passed);
}

#[test]
fn rc_report_aggregation() {
    let l = 3.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0 * l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.add_member(n1, n2, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n2, 5.0e5, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();

    let r = m.solve().unwrap();
    let rep = check_rc_members(&m, &r, &[spec(0), spec(1)]).unwrap();
    assert_eq!(rep.checks.len(), 2);
    assert!(rep.passed());
    assert!(rep.governing().is_some());
    assert!(rep.max_ratio() > 0.0);
}

#[test]
fn rc_validation_errors() {
    let l = 1.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 1.0e5, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();

    // Out-of-bounds member.
    assert!(matches!(
        check_rc_members(&m, &r, &[spec(7)]),
        Err(FemError::InvalidMember(_))
    ));

    // Invalid moment axis.
    let mut bad_axis = spec(0);
    bad_axis.moment_axis = Dof3D::Ux;
    assert!(matches!(
        check_rc_members(&m, &r, &[bad_axis]),
        Err(FemError::InvalidMember(_))
    ));

    // Section / material validation.
    assert!(RcSection::new(0.3, 0.5, 0.5, 0.06, 1e-3, 0.0, 1e-4, 0.2).is_err());
    assert!(RcSection::new(0.3, 0.5, 0.44, 0.5, 1e-3, 0.0, 1e-4, 0.2).is_err());
    assert!(RcSection::new(0.3, 0.5, 0.44, 0.06, 0.0, 0.0, 1e-4, 0.2).is_err());
    assert!(ConcreteMaterial::new(-1.0).is_err());
    assert!(RebarMaterial::new(0.0, ESR).is_err());
    assert!(RebarMaterial::new(FYR, f64::NAN).is_err());
}
