//! GB 50017 subset: hand-checkable tests.
//!
//! Every expected number below is either an exact code expression
//! (`N = A f`) or an independently evaluated constant documented in the test.

use design_codes::gb50017::{
    buckling_coefficient, normalized_slenderness, radius_of_gyration, shear_strength, slenderness,
};
use design_codes::units::SteelSectionMm;
use design_codes::*;

fn section() -> SteelSection {
    SteelSection {
        area: 1.0e-2,
        area_net: 1.0e-2,
        wy: 1.0e-3,
        wz: 2.0e-4,
        iy: 1.0e-4,
        iz: 2.0e-5,
        tw: 0.01,
        hw: 0.4,
    }
}

fn material() -> SteelMaterial {
    SteelMaterial {
        fy: 235.0e6,
        f: 215.0e6,
        e: 206.0e9,
        g: 79.0e9,
    }
}

fn input(forces: MemberForces) -> DesignInput {
    DesignInput::new(forces, section(), material(), 4.0)
}

fn assert_rel(got: f64, want: f64, tolerance: f64, what: &str) {
    let scale = want.abs().max(1.0);
    let error = (got - want).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: got {got:.17e}, want {want:.17e}, relative error {error:.3e}"
    );
}

fn compression_check(report: &MemberDesignReport) -> &CheckResult {
    report
        .checks
        .iter()
        .find(|c| c.name == "axial_compression_buckling")
        .expect("compression check present")
}

fn check_named<'a>(report: &'a MemberDesignReport, name: &str) -> &'a CheckResult {
    report
        .checks
        .iter()
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("check `{name}` present"))
}

/// A millimetre section and the equivalent SI section must produce identical
/// utilisations. A wrong exponent (the classic factor-of-1000 slip) changes a
/// result by orders of magnitude, so this catches it.
#[test]
fn unit_conversion_is_single_sourced() {
    let from_mm = SteelSectionMm::new(
        10_000.0, // mm²  -> 1.0e-2 m²
        9_000.0,  // mm²  -> 9.0e-3 m²
        1.0e6,    // mm³  -> 1.0e-3 m³
        2.0e5,    // mm³  -> 2.0e-4 m³
        1.0e8,    // mm⁴  -> 1.0e-4 m⁴
        2.0e7,    // mm⁴  -> 2.0e-5 m⁴
        10.0,     // mm   -> 1.0e-2 m
        400.0,    // mm   -> 4.0e-1 m
    )
    .to_si();

    let si = SteelSection {
        area: 1.0e-2,
        area_net: 9.0e-3,
        wy: 1.0e-3,
        wz: 2.0e-4,
        iy: 1.0e-4,
        iz: 2.0e-5,
        tw: 1.0e-2,
        hw: 4.0e-1,
    };

    for (got, want, what) in [
        (from_mm.area, si.area, "area"),
        (from_mm.area_net, si.area_net, "area_net"),
        (from_mm.wy, si.wy, "wy"),
        (from_mm.wz, si.wz, "wz"),
        (from_mm.iy, si.iy, "iy"),
        (from_mm.iz, si.iz, "iz"),
        (from_mm.tw, si.tw, "tw"),
        (from_mm.hw, si.hw, "hw"),
    ] {
        assert_rel(got, want, 1.0e-12, what);
    }

    // A deliberate 1000x slip in the area exponent would give 10.0 m² here.
    assert!((from_mm.area - 0.01).abs() < 1.0e-15);

    let forces = MemberForces::new(-1.0e6, 1.0e4, 3.0e3, 2.0e5, 1.0e4);
    let si_report = check_member(&DesignInput::new(forces, si, material(), 4.0)).unwrap();
    let mm_report = check_member(&DesignInput::new(forces, from_mm, material(), 4.0)).unwrap();

    assert_eq!(si_report.checks.len(), mm_report.checks.len());
    for (a, b) in si_report.checks.iter().zip(&mm_report.checks) {
        assert_eq!(a.name, b.name);
        assert_rel(b.utilization, a.utilization, 1.0e-12, a.name);
    }
}

#[test]
fn axial_tension_at_capacity_is_unity() {
    let f = material().f;
    let area = section().area_net;

    let at_capacity =
        check_member(&input(MemberForces::new(area * f, 0.0, 0.0, 0.0, 0.0))).unwrap();
    assert_rel(
        check_named(&at_capacity, "axial_tension").utilization,
        1.0,
        1.0e-12,
        "N = A_n f",
    );

    let half = check_member(&input(MemberForces::new(
        0.5 * area * f,
        0.0,
        0.0,
        0.0,
        0.0,
    )))
    .unwrap();
    assert_rel(
        check_named(&half, "axial_tension").utilization,
        0.5,
        1.0e-12,
        "N = 0.5 A_n f",
    );

    let zero = check_member(&input(MemberForces::default())).unwrap();
    assert_eq!(check_named(&zero, "axial_tension").utilization, 0.0);
}

/// Stocky: `λ_n ≤ 0.215` gives `φ ≈ 1`. Slender: `φ < 1`, and the compression
/// utilisation grows monotonically as the effective length grows.
#[test]
fn axial_compression_uses_slenderness() {
    let fy = material().fy;
    let e = material().e;
    let s = section();
    let rz = radius_of_gyration(s.iz, s.area);
    assert_rel(rz, (2.0e-5_f64 / 1.0e-2).sqrt(), 1.0e-12, "i_z");

    let stocky_phi = buckling_coefficient(normalized_slenderness(slenderness(0.5, rz), fy, e));
    assert!(stocky_phi > 0.99, "stocky column φ = {stocky_phi}");

    let slender_phi = buckling_coefficient(normalized_slenderness(slenderness(8.0, rz), fy, e));
    assert!(slender_phi < 1.0, "slender column φ = {slender_phi}");

    let compression_at = |length: f64| {
        let i = DesignInput::new(
            MemberForces::new(-1.0e6, 0.0, 0.0, 0.0, 0.0),
            section(),
            material(),
            length,
        );
        compression_check(&check_member(&i).unwrap()).utilization
    };

    let stocky = compression_at(1.0);
    let slender = compression_at(8.0);
    assert!(
        slender > stocky,
        "utilisation must rise with length: {stocky} -> {slender}"
    );

    let mut previous = 0.0;
    for step in 0..=24 {
        let length = 1.0 + 0.5 * step as f64;
        let util = compression_at(length);
        assert!(
            util >= previous,
            "non-monotonic at L = {length}: {previous} -> {util}"
        );
        previous = util;
    }
}

#[test]
fn bending_and_shear_at_capacity() {
    let f = material().f;
    let s = section();

    let bending_moment = 1.05 * s.wy * f;
    let bending = check_member(&input(MemberForces::new(
        0.0,
        bending_moment,
        0.0,
        0.0,
        0.0,
    )))
    .unwrap();
    assert_rel(
        check_named(&bending, "bending_major").utilization,
        1.0,
        1.0e-12,
        "M = γ_x W_y f",
    );

    let shear_force = s.web_area() * shear_strength(f);
    let shear = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, shear_force, 0.0))).unwrap();
    assert_rel(
        check_named(&shear, "shear").utilization,
        1.0,
        1.0e-12,
        "V = A_w f_v",
    );

    // Half of each capacity.
    let half_bending = check_member(&input(MemberForces::new(
        0.0,
        0.5 * bending_moment,
        0.0,
        0.0,
        0.0,
    )))
    .unwrap();
    assert_rel(
        check_named(&half_bending, "bending_major").utilization,
        0.5,
        1.0e-12,
        "M = 0.5 γ_x W_y f",
    );

    let half_shear = check_member(&input(MemberForces::new(
        0.0,
        0.0,
        0.0,
        0.5 * shear_force,
        0.0,
    )))
    .unwrap();
    assert_rel(
        check_named(&half_shear, "shear").utilization,
        0.5,
        1.0e-12,
        "V = 0.5 A_w f_v",
    );
}

/// 0.5 axial + 0.5 bending is 1.0 in the clause 8.1.1 interaction: the sum
/// bites, and the combined check governs.
#[test]
fn combined_interaction_exceeds_either_alone() {
    let f = material().f;
    let s = section();
    let n = 0.5 * s.area_net * f;
    let my = 0.5 * 1.05 * s.wy * f;

    let report = check_member(&input(MemberForces::new(n, my, 0.0, 0.0, 0.0))).unwrap();
    let tension = check_named(&report, "axial_tension").utilization;
    let bending = check_named(&report, "bending_major").utilization;
    let combined = check_named(&report, "combined_axial_bending").utilization;

    assert_rel(tension, 0.5, 1.0e-12, "axial term");
    assert_rel(bending, 0.5, 1.0e-12, "bending term");
    assert!(
        combined > 0.5,
        "interaction must exceed either term alone, got {combined}"
    );
    assert_rel(combined, 1.0, 1.0e-12, "combined utilisation");

    let governing = report
        .governing
        .expect("loaded member has a governing check");
    assert_eq!(report.checks[governing].name, "combined_axial_bending");
    assert!(report.checks[governing].governing);
}

/// Fully worked example, hand-computable from the values stated here.
///
/// Source values:
/// - `f_y = 235 MPa`, `f = 215 MPa` for Q235 steel, `t ≤ 16 mm`
///   (GB 50017-2017 Table 4.4.1), `E = 206 GPa`.
/// - Section: `A = 0.01 m²`, `A_n = 0.009 m²`, `W_y = 1.0e-3 m³`,
///   `W_z = 2.0e-4 m³`, `I_y = 1.0e-4 m⁴`, `I_z = 2.5e-5 m⁴`,
///   `h_w = 0.4 m`, `t_w = 0.01 m`.
/// - `L = 4 m`, `μ_y = μ_z = 1`, `γ_x = 1.05`.
/// - Forces: `N = −1.0e6 N` (compression), `M_y = 1.0e4 N·m`, `V = 2.0e5 N`.
///
/// Hand calculation:
/// ```text
/// λ_y = 4/0.1 = 40            λ_z = 4/0.05 = 80  (z governs)
/// λ_n = (80/π)·√(235e6/206e9) = 0.8600831417196085
/// s   = λ_n² = 0.7397430106702723
/// b   = 0.965 + 0.300·λ_n + s = 1.9627679531861548
/// φ   = (b − √(b² − 4s)) / (2s) = 0.6877551102768032
/// N_c = φ A f = 1 478 673.487095127 N
/// M_c = γ_x W_y f = 225 750 N·m
/// V_c = h_w t_w · 0.58f = 0.004 · 124.7e6 = 498 800 N
/// combined = 1e6/(0.009·215e6) + 1e4/225750 = 0.56109265411591
/// ```
#[test]
fn hand_computed_example() {
    let s = SteelSection {
        area: 1.0e-2,
        area_net: 9.0e-3,
        wy: 1.0e-3,
        wz: 2.0e-4,
        iy: 1.0e-4,
        iz: 2.5e-5,
        tw: 0.01,
        hw: 0.4,
    };
    let m = material();
    let input = DesignInput::new(MemberForces::new(-1.0e6, 1.0e4, 0.0, 2.0e5, 0.0), s, m, 4.0);

    // Slenderness and stability coefficient (independently evaluated above).
    let lambda_y = slenderness(input.length, radius_of_gyration(s.iy, s.area));
    let lambda_z = slenderness(input.length, radius_of_gyration(s.iz, s.area));
    assert_rel(lambda_y, 40.0, 1.0e-12, "λ_y");
    assert_rel(lambda_z, 80.0, 1.0e-12, "λ_z");

    let lambda_n = normalized_slenderness(lambda_z, m.fy, m.e);
    assert_rel(lambda_n, 0.8600831417196085, 1.0e-12, "λ_n");

    let phi = buckling_coefficient(lambda_n);
    assert_rel(phi, 0.6877551102768032, 1.0e-12, "φ");

    let report = check_member(&input).unwrap();

    let tension = check_named(&report, "axial_tension");
    assert_eq!(tension.demand, 0.0, "compression must not drive tension");
    assert_rel(tension.capacity, 9.0e-3 * 215.0e6, 1.0e-12, "A_n f");

    let compression = check_named(&report, "axial_compression_buckling");
    assert_rel(compression.capacity, 1_478_673.487095127, 1.0e-12, "φ A f");
    assert_rel(compression.demand, 1.0e6, 1.0e-12, "compression demand");
    assert_rel(
        compression.utilization,
        0.6762818220028498,
        1.0e-12,
        "compression utilisation",
    );

    let bending = check_named(&report, "bending_major");
    assert_rel(bending.capacity, 225_750.0, 1.0e-12, "γ_x W_y f");
    assert_rel(
        bending.utilization,
        0.04429678848283499,
        1.0e-12,
        "bending utilisation",
    );

    let shear = check_named(&report, "shear");
    assert_rel(shear.capacity, 498_800.0, 1.0e-12, "A_w f_v");
    assert_rel(
        shear.utilization,
        0.400962309542903,
        1.0e-12,
        "shear utilisation",
    );

    let combined = check_named(&report, "combined_axial_bending");
    assert_rel(
        combined.utilization,
        0.56109265411591,
        1.0e-12,
        "combined utilisation",
    );

    assert_rel(
        report.max_utilization,
        0.6762818220028498,
        1.0e-12,
        "max utilisation",
    );
    assert_eq!(
        report.checks[report.governing.unwrap()].name,
        "axial_compression_buckling"
    );
}

#[test]
fn zero_forces_give_zero_utilization() {
    let report = check_member(&input(MemberForces::default())).unwrap();
    assert_eq!(report.checks.len(), 5);
    for check in &report.checks {
        assert_eq!(check.utilization, 0.0, "{} is not zero", check.name);
        assert!(check.demand == 0.0);
        assert!(check.capacity > 0.0 && check.capacity.is_finite());
    }
    assert_eq!(report.max_utilization, 0.0);
    assert_eq!(report.governing, None);
    assert!(report.checks.iter().all(|c| !c.governing));
}

#[test]
fn governing_check_is_the_maximum() {
    let report = check_member(&input(MemberForces::new(-1.0e6, 1.0e4, 0.0, 2.0e5, 0.0))).unwrap();

    let largest = report
        .checks
        .iter()
        .map(|c| c.utilization)
        .fold(f64::NEG_INFINITY, f64::max);
    assert_eq!(report.max_utilization, largest);

    let index = report.governing.expect("governing check");
    assert_eq!(report.checks[index].utilization, largest);
    assert_eq!(report.checks[index].name, "axial_compression_buckling");
    assert_eq!(
        report.checks.iter().filter(|c| c.governing).count(),
        1,
        "exactly one check may be marked governing"
    );
}

/// The crate has no way to compute an unimplemented limit state, but it does
/// expose the request flags. They must fail loudly, never return a silent pass.
#[test]
fn not_implemented_is_documented() {
    let mut options = DesignOptions::default();
    options.check_lateral_torsional_buckling = true;
    let mut i = input(MemberForces::new(-1.0e6, 0.0, 0.0, 0.0, 0.0));
    i.options = options;

    let error = check_member(&i).expect_err("LTB must be refused");
    match &error {
        DesignError::UnimplementedLimitState { limit_state } => {
            assert!(limit_state.contains("lateral-torsional"));
        }
        other => panic!("unexpected error: {other:?}"),
    }
    assert!(error.to_string().contains("not implemented"));

    for (set, needle) in [
        (
            DesignOptions {
                check_local_buckling: true,
                ..Default::default()
            },
            "local buckling",
        ),
        (
            DesignOptions {
                check_seismic: true,
                ..Default::default()
            },
            "seismic",
        ),
    ] {
        i.options = set;
        let error = check_member(&i).expect_err("unimplemented limit state must be refused");
        assert!(error.to_string().contains(needle), "{error}");
    }
}

#[test]
fn invalid_input_is_rejected() {
    let mut zero_area = input(MemberForces::default());
    zero_area.section.area = 0.0;
    assert!(matches!(
        check_member(&zero_area),
        Err(DesignError::NonPositive {
            field: "section.area",
            ..
        })
    ));

    let nan_force = input(MemberForces::new(f64::NAN, 0.0, 0.0, 0.0, 0.0));
    assert!(matches!(
        check_member(&nan_force),
        Err(DesignError::NotFinite { field: "forces.n" })
    ));
}
