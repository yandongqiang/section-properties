//! GB 50010, P–M interaction diagram and biaxial check tests.

#![allow(non_snake_case)]

use structural_analysis::{
    ConcreteMaterial, Dof3D, FemError, FrameModel3D, FrameSection3D, RcDesignCode,
    RcLayeredSection, RcMemberDesignSpec, RcSection, RebarLayer, RebarMaterial, check_biaxial,
    check_rc_members, design_pm_diagram, nominal_pm_diagram,
};

const E_SECTION: f64 = 200e9;
const G_SECTION: f64 = 80e9;
const FC_GB: f64 = 14.3e6; // ~C30 design compressive strength
const FT_GB: f64 = 1.43e6; // ~C30 design tensile strength
const FY_GB: f64 = 360e6; // HRB400 design yield
const ESR: f64 = 200e9;

fn frame_section() -> FrameSection3D {
    FrameSection3D::new(E_SECTION, G_SECTION, 0.02, 2e-4, 1e-4, 1e-4).unwrap()
}

fn rc_section() -> RcSection {
    RcSection::new(0.3, 0.5, 0.44, 0.06, 1500e-6, 0.0, 142e-6, 0.2).unwrap()
}

fn gb_spec(member_idx: usize) -> RcMemberDesignSpec {
    RcMemberDesignSpec {
        member_idx,
        concrete: ConcreteMaterial::with_tensile(FC_GB, FT_GB).unwrap(),
        rebar: RebarMaterial::new(FY_GB, ESR).unwrap(),
        section: rc_section(),
        moment_axis: Dof3D::Rz,
        code: RcDesignCode::Gb50010,
    }
}

fn cantilever(l: f64, fx: f64, fy: f64) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, frame_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, fx, fy, 0.0, 0.0, 0.0, 0.0).unwrap();
    m
}

// --- GB 50010 ---------------------------------------------------------------

#[test]
fn gb_flexural_strength() {
    let l = 4.0;
    let q = 1.0e4;
    let m = cantilever(l, 0.0, q);
    let r = m.solve().unwrap();
    let c = &check_rc_members(&m, &r, &[gb_spec(0)]).unwrap().checks[0];

    // x = fy As / (alpha1 fc b); Mu = fy As (d - x/2).
    let x = FY_GB * 1500e-6 / (1.0 * FC_GB * 0.3);
    let expected = FY_GB * 1500e-6 * (0.44 - x / 2.0);

    assert!((x - 0.125874).abs() < 1e-5, "x drifted: {x}");
    assert!(
        (c.phi_mn - expected).abs() < 1e-6 * expected,
        "phi_mn: got {}, expected {}",
        c.phi_mn,
        expected
    );
    assert!((c.phi_mn - 203_614.0).abs() < 1.0);
    assert!((c.flexure_ratio - (q * l) / expected).abs() < 1e-12);
}

#[test]
fn gb_shear_strength() {
    let l = 0.5;
    let q = 2.6e5;
    let m = cantilever(l, 0.0, q);
    let r = m.solve().unwrap();
    let c = &check_rc_members(&m, &r, &[gb_spec(0)]).unwrap().checks[0];

    let vc = 0.7 * FT_GB * 0.3 * 0.44;
    let vs = FY_GB * (142e-6 / 0.2) * 0.44;
    let expected = vc + vs;
    assert!((c.phi_vn - expected).abs() < 1e-6 * expected);
    assert!((c.phi_vn - 244_596.0).abs() < 1.0);
    assert!(!c.passed);
}

#[test]
fn gb_shear_requires_tensile_strength() {
    let l = 0.5;
    let q = 2.0e5;
    let m = cantilever(l, 0.0, q);
    let r = m.solve().unwrap();
    let mut spec = gb_spec(0);
    spec.concrete = ConcreteMaterial::new(FC_GB).unwrap(); // no ft
    assert!(matches!(
        check_rc_members(&m, &r, &[spec]),
        Err(FemError::InvalidInput(_))
    ));
}

#[test]
fn gb_max_axial() {
    let l = 3.0;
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
    m.add_nodal_load(n1, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let c = &check_rc_members(&m, &r, &[gb_spec(0)]).unwrap().checks[0];

    let expected = 0.9 * (FC_GB * (0.15 - 1500e-6) + FY_GB * 1500e-6);
    assert!((c.phi_pn_max - expected).abs() < 1e-9 * expected);
    assert!((c.phi_pn_max - 2_397_195.0).abs() < 1.0);
}

// --- P–M interaction diagram ------------------------------------------------

fn singly_reinforced() -> RcLayeredSection {
    RcLayeredSection::rectangle(0.3, 0.5)
        .unwrap()
        .with_layer(1500e-6, 0.44)
        .unwrap()
}

#[test]
fn nominal_pm_matches_classic_flexure() {
    let s = singly_reinforced();
    let fc = ConcreteMaterial::new(30e6).unwrap();
    let rebar = RebarMaterial::new(420e6, ESR).unwrap();
    let d = nominal_pm_diagram(&s, &fc, &rebar, RcDesignCode::Aci318, 4000).unwrap();

    // Pure flexion (p = 0): Mn = As fy (d - a/2), a = As fy / (0.85 fc b).
    let a = 1500e-6 * 420e6 / (0.85 * 30e6 * 0.3);
    let mn = 1500e-6 * 420e6 * (0.44 - a / 2.0);
    assert!(
        (d.moment_at(0.0) - mn).abs() < 500.0,
        "Mn = {} vs {}",
        d.moment_at(0.0),
        mn
    );

    // Pure compression: 0.85 fc b h + fy Ast.
    let p0 = 0.85 * 30e6 * (0.3 * 0.5) + 420e6 * 1500e-6;
    assert!((d.max_axial() - p0).abs() < 0.01 * p0);
}

#[test]
fn design_pm_applies_phi_and_caps_compression() {
    let s = singly_reinforced();
    let fc = ConcreteMaterial::new(30e6).unwrap();
    let rebar = RebarMaterial::new(420e6, ESR).unwrap();
    let d = design_pm_diagram(&s, &fc, &rebar, RcDesignCode::Aci318, 4000).unwrap();

    // Tension-controlled pure moment -> phi = 0.90.
    let a = 1500e-6 * 420e6 / (0.85 * 30e6 * 0.3);
    let mn = 1500e-6 * 420e6 * (0.44 - a / 2.0);
    assert!((d.moment_at(0.0) - 0.9 * mn).abs() < 500.0);

    // Compression branch capped at phi Pn,max.
    let cap = 0.65 * 0.80 * (0.85 * 30e6 * (0.3 * 0.5 - 1500e-6) + 420e6 * 1500e-6);
    assert!(
        (d.max_axial() - cap).abs() < 1e-6 * cap,
        "{} vs {}",
        d.max_axial(),
        cap
    );
}

#[test]
fn pm_diagram_requires_reinforcement() {
    let s = RcLayeredSection::rectangle(0.3, 0.5).unwrap();
    let fc = ConcreteMaterial::new(30e6).unwrap();
    let rebar = RebarMaterial::new(420e6, ESR).unwrap();
    assert!(nominal_pm_diagram(&s, &fc, &rebar, RcDesignCode::Aci318, 100).is_err());
    assert!(design_pm_diagram(&s, &fc, &rebar, RcDesignCode::Aci318, 100).is_err());
}

// --- Biaxial check ----------------------------------------------------------

fn square_section() -> RcLayeredSection {
    RcLayeredSection::new(
        0.4,
        0.4,
        vec![
            RebarLayer {
                area: 1500e-6,
                depth: 0.08,
            },
            RebarLayer {
                area: 1500e-6,
                depth: 0.32,
            },
        ],
    )
    .unwrap()
}

#[test]
fn biaxial_load_contour() {
    let s = square_section();
    let fc = ConcreteMaterial::new(30e6).unwrap();
    let rebar = RebarMaterial::new(420e6, ESR).unwrap();
    let pu = 1.0e6;

    // Symmetric section -> equal capacities about both axes.
    let probe =
        check_biaxial(&s, &s, &fc, &rebar, RcDesignCode::Aci318, 1.0, pu, 0.0, 0.0).unwrap();
    assert!((probe.phi_mny - probe.phi_mnz).abs() < 1e-9);
    assert!(probe.phi_mny > 0.0);

    // 50 % + 50 % is on the contour for alpha = 1.
    let half = 0.5 * probe.phi_mny;
    let on = check_biaxial(
        &s,
        &s,
        &fc,
        &rebar,
        RcDesignCode::Aci318,
        1.0,
        pu,
        half,
        half,
    )
    .unwrap();
    assert!((on.interaction - 1.0).abs() < 1e-9);
    assert!(on.passed);

    // 60 % + 60 % exceeds it.
    let over = check_biaxial(
        &s,
        &s,
        &fc,
        &rebar,
        RcDesignCode::Aci318,
        1.0,
        pu,
        0.6 * probe.phi_mny,
        0.6 * probe.phi_mnz,
    )
    .unwrap();
    assert!((over.interaction - 1.2).abs() < 1e-9);
    assert!(!over.passed);

    // Invalid alpha.
    assert!(check_biaxial(&s, &s, &fc, &rebar, RcDesignCode::Aci318, 0.0, pu, 0.0, 0.0).is_err());
}
