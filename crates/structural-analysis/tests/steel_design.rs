//! Steel member design check tests (AISC 360 LRFD and GB 50017).
//!
//! Each test drives a small 3-D frame to produce known end forces, then
//! verifies the design module's demand/capacity ratios against hand
//! calculations.

#![allow(non_snake_case)]

use structural_analysis::steel_design::gb_phi;
use structural_analysis::{
    DesignCode, Dof3D, FemError, FrameModel3D, FrameSection3D, MemberDesignSpec, SteelMaterial,
    SteelSection, check_steel_members,
};

const E: f64 = 200e9;
const G: f64 = 80e9;
const FY: f64 = 355e6;
const B: f64 = 0.1;
const H: f64 = 0.2;
const J_RECT: f64 = 2.4e-4;

fn frame_section() -> FrameSection3D {
    let area = B * H;
    let iy = B * H * H * H / 12.0;
    let iz = H * B * B * B / 12.0;
    FrameSection3D::new(E, G, area, iy, iz, J_RECT).unwrap()
}

fn steel_section() -> SteelSection {
    SteelSection::rectangle(B, H).unwrap()
}

fn material() -> SteelMaterial {
    SteelMaterial::new(FY, E).unwrap()
}

fn spec(code: DesignCode, member_idx: usize, l: f64) -> MemberDesignSpec {
    MemberDesignSpec {
        member_idx,
        code,
        material: material(),
        section: steel_section(),
        k_y: 1.0,
        k_z: 1.0,
        l_y: l,
        l_z: l,
    }
}

// ---------------------------------------------------------------------------
// AISC 360 LRFD
// ---------------------------------------------------------------------------

#[test]
fn aisc_tension_yield_ratio() {
    let l = 2.0;
    let p = 1.0e6;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Aisc360Lrfd, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let cap = 0.9 * FY * B * H;
    assert!((c.phi_pn_tension - cap).abs() < 1e-9 * cap);
    assert!((c.n_tension - p).abs() < 1e-6 * p);
    assert!((c.axial_ratio - p / cap).abs() < 1e-12);
    assert_eq!(c.governing_ratio, c.axial_ratio);
    assert!(c.passed);
}

fn aisc_compression_expected(area: f64, r: f64, kl: f64) -> f64 {
    let fe = std::f64::consts::PI.powi(2) * E / (kl / r).powi(2);
    let limit = 4.71 * (E / FY).sqrt();
    let fcr = if kl / r <= limit {
        0.658f64.powf(FY / fe) * FY
    } else {
        0.877 * fe
    };
    0.9 * fcr * area
}

#[test]
fn aisc_compression_governing_axis() {
    let l = 18.0; // long, slender -> elastic Euler
    let p = 5.0e4;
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
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Aisc360Lrfd, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let area = B * H;
    let rz = (H * B * B * B / 12.0 / area).sqrt();
    let ry = (B * H * H * H / 12.0 / area).sqrt();
    let expected =
        aisc_compression_expected(area, rz, l).min(aisc_compression_expected(area, ry, l));

    assert!(
        (c.phi_pn_compression - expected).abs() < 1e-9 * expected,
        "got {}, expected {}",
        c.phi_pn_compression,
        expected
    );
    // Elastic Euler regime: Fcr / fy < 1.
    assert!(c.phi_pn_compression < 0.9 * FY * area);
    assert!((c.n_compression - p).abs() < 1e-6 * p);
    assert!(c.passed);
}

#[test]
fn aisc_flexure_about_strong_axis() {
    let l = 2.0;
    let q = 1.0e4; // local y tip load -> Mz at the fixed end
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Aisc360Lrfd, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let zz = H * B * B / 4.0;
    let cap = 0.9 * FY * zz;
    assert!(
        (c.phi_mn_z - cap).abs() < 1e-9 * cap,
        "phi_mn_z={}",
        c.phi_mn_z
    );
    assert!((c.m_z - q * l).abs() < 1e-6 * q * l, "m_z={}", c.m_z);
    assert!((c.moment_z_ratio - (q * l) / cap).abs() < 1e-12);
    assert!(c.moment_y_ratio.abs() < 1e-12);
    assert_eq!(c.governing_ratio, c.moment_z_ratio);
}

#[test]
fn aisc_shear_along_local_y() {
    let l = 0.5;
    let q = 1.0e5;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Aisc360Lrfd, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let cap = 0.6 * FY * (5.0 / 6.0 * B * H);
    assert!((c.phi_vn_y - cap).abs() < 1e-9 * cap);
    assert!((c.v_y - q).abs() < 1e-6 * q);
    assert!((c.shear_ratio - q / cap).abs() < 1e-12);
}

#[test]
fn aisc_interaction_h1() {
    let l = 2.0;
    let p = 2.0e6; // tension, ratio > 0.2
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
    m.add_nodal_load(n1, p, q, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Aisc360Lrfd, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let pr_pc = c.n_tension / c.phi_pn_tension;
    assert!(pr_pc >= 0.2);
    let expected = pr_pc + 8.0 / 9.0 * c.moment_z_ratio;
    assert!(
        (c.interaction_ratio - expected).abs() < 1e-12,
        "got {}, expected {}",
        c.interaction_ratio,
        expected
    );
    assert_eq!(c.governing_ratio, c.interaction_ratio);
    assert!(c.passed);
}

// ---------------------------------------------------------------------------
// GB 50017
// ---------------------------------------------------------------------------

#[test]
fn gb_phi_reference_values() {
    // Class-b curve continuity at λ̄ = 0.215 and known closed-form values.
    let phi_prev = gb_phi(0.215 - 1e-9);
    let phi_at = gb_phi(0.215);
    assert!((phi_prev - phi_at).abs() < 1e-6, "curve discontinuity");
    assert!((phi_at - 0.96997).abs() < 1e-4, "phi(0.215)={phi_at}");
    assert!(
        (gb_phi(0.5) - 0.871_77).abs() < 1e-4,
        "phi(0.5)={}",
        gb_phi(0.5)
    );
    assert!(
        (gb_phi(1.0) - 0.600_95).abs() < 1e-4,
        "phi(1.0)={}",
        gb_phi(1.0)
    );
    assert_eq!(gb_phi(0.0), 1.0);
    assert_eq!(gb_phi(-1.0), 1.0);
}

#[test]
fn gb_tension_uses_design_strength() {
    let l = 2.0;
    let p = 1.0e6;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(n1, d, 0.0).unwrap();
    }
    m.add_nodal_load(n1, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Gb50017, 0, l)]).unwrap();
    let c = &rep.checks[0];
    assert!((c.phi_pn_tension - FY * B * H).abs() < 1e-9 * FY * B * H);
}

#[test]
fn gb_compression_column_curve() {
    let area = B * H;
    let rz = (H * B * B * B / 12.0 / area).sqrt();
    let ry = (B * H * H * H / 12.0 / area).sqrt();
    // Choose the length so the z-axis normalised slenderness is exactly 1.0.
    let l = std::f64::consts::PI * rz / (FY / E).sqrt();

    let p = 1.0e5;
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
    let rep = check_steel_members(&m, &r, &[spec(DesignCode::Gb50017, 0, l)]).unwrap();
    let c = &rep.checks[0];

    let phi = gb_phi(1.0);
    let _ = ry; // z governs
    let expected = phi * area * FY;
    assert!(
        (c.phi_pn_compression - expected).abs() < 1e-6 * expected,
        "got {}, expected {}",
        c.phi_pn_compression,
        expected
    );
}

// ---------------------------------------------------------------------------
// Report aggregation and validation
// ---------------------------------------------------------------------------

#[test]
fn report_governing_and_pass_flag() {
    let l = 2.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0 * l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.add_member(n1, n2, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.fix_dof(n1, Dof3D::Uy, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Uz, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Rx, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Ry, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Rz, 0.0).unwrap();
    m.add_nodal_load(n2, 1.0e6, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();

    let r = m.solve().unwrap();
    let specs = [
        spec(DesignCode::Aisc360Lrfd, 0, l),
        spec(DesignCode::Aisc360Lrfd, 1, l),
    ];
    let rep = check_steel_members(&m, &r, &specs).unwrap();
    assert_eq!(rep.checks.len(), 2);
    assert!(rep.passed());
    assert!(rep.max_ratio() > 0.0);
    assert!(rep.max_ratio() <= 1.0);
    let g = rep.governing().unwrap();
    assert!(g.governing_ratio >= rep.checks[0].governing_ratio);
}

#[test]
fn design_validation_errors() {
    let l = 1.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 1.0e3, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();

    // Out-of-bounds member.
    let bad = spec(DesignCode::Aisc360Lrfd, 5, l);
    assert!(matches!(
        check_steel_members(&m, &r, &[bad]),
        Err(FemError::InvalidMember(_))
    ));

    // Non-positive effective length factor.
    let mut bad_spec = spec(DesignCode::Aisc360Lrfd, 0, l);
    bad_spec.k_y = 0.0;
    assert!(matches!(
        check_steel_members(&m, &r, &[bad_spec]),
        Err(FemError::InvalidInput(_))
    ));

    // Material / section validation.
    assert!(SteelMaterial::new(-1.0, E).is_err());
    assert!(SteelMaterial::new(FY, f64::NAN).is_err());
    assert!(SteelSection::rectangle(0.0, H).is_err());
    assert!(SteelSection::rectangle(B, f64::INFINITY).is_err());
    assert!(
        SteelSection::from_properties(
            0.01,
            1e-5,
            1e-5,
            1e-4,
            1e-4,
            Some(-1.0),
            None,
            0.01,
            0.01,
            structural_analysis::SectionSlenderness::Compact
        )
        .is_err()
    );
}
