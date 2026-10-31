//! EN 1993-1-1 subset: hand-checkable tests.
//!
//! Every expected number is either an exact code expression or an
//! independently evaluated constant documented in the test.

use design_codes::*;

fn section() -> SteelSection {
    SteelSection {
        area: 1.0e-2,
        area_net: 1.0e-2,
        wy: 1.0e-3,
        wz: 2.0e-4,
        iy: 1.0e-4,
        iz: 2.0e-5,
        sy: 5.0e-4,
        sz: 2.0e-4,
        tw: 0.01,
        hw: 0.4,
        bf: 0.075,
        tf: 0.01,
        j: 1.0e-7,
        iw: 1.0e-8,
    }
}

fn material() -> SteelMaterial {
    SteelMaterial {
        fy: 235.0e6,
        f: 235.0e6,
        e: 200.0e9,
        g: 80.0e9,
    }
}

fn input(forces: MemberForces) -> DesignInput {
    let mut i = DesignInput::new(forces, section(), material(), 4.0);
    i.code = DesignCode::En1993;
    i
}

fn assert_rel(got: f64, want: f64, tolerance: f64, what: &str) {
    let scale = want.abs().max(1.0);
    let error = (got - want).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: got {got:.17e}, want {want:.17e}, relative error {error:.3e}"
    );
}

fn check_by_name<'a>(report: &'a MemberDesignReport, name: &str) -> &'a CheckResult {
    report
        .checks
        .iter()
        .find(|c| c.name == name)
        .unwrap_or_else(|| panic!("check '{name}' not found"))
}

// ── Axial tension ───────────────────────────────────────────────────

#[test]
fn axial_tension_matches_hand_calc() {
    let n = 100e3;
    let report = check_member(&input(MemberForces::new(n, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "axial_tension");
    let want = n / (1.0e-2 * 235.0e6);
    assert_rel(c.utilization, want, 1e-12, "tension util");
}

#[test]
fn axial_tension_inactive_for_compression() {
    let report = check_member(&input(MemberForces::new(-200e3, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "axial_tension");
    assert_eq!(c.utilization, 0.0);
}

// ── Bending ─────────────────────────────────────────────────────────

#[test]
fn bending_major_matches_hand_calc() {
    let m = 50e3;
    let report = check_member(&input(MemberForces::new(0.0, m, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "bending_major");
    let want = m / (1.0e-3 * 235.0e6);
    assert_rel(c.utilization, want, 1e-12, "bending util");
}

// ── Shear ───────────────────────────────────────────────────────────

#[test]
fn shear_matches_hand_calc() {
    let v = 30e3;
    let report = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, v, 0.0))).unwrap();
    let c = check_by_name(&report, "shear");
    let av: f64 = 1.0e-2 - 2.0 * 0.075 * 0.01;
    let av = av.max(0.4 * 0.01);
    let want = v / (av * 235.0e6 / 3.0_f64.sqrt());
    assert_rel(c.utilization, want, 1e-10, "shear util");
}

// ── Combined axial + bending ───────────────────────────────────────

#[test]
fn combined_is_sum_of_terms() {
    let n = 50e3;
    let my = 20e3;
    let mz = 5e3;
    let report = check_member(&input(MemberForces::new(n, my, mz, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "combined_axial_bending");
    let f = 235.0e6;
    let want = n.abs() / (1.0e-2 * f) + my.abs() / (1.0e-3 * f) + mz.abs() / (2.0e-4 * f);
    assert_rel(c.utilization, want, 1e-12, "combined util");
}

// ── Section classification ─────────────────────────────────────────

#[test]
fn section_classification_epsilon_is_1_for_s235() {
    let report = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "section_classification");
    let eps: f64 = 1.0;
    let flange_ratio = 0.075 / 0.01;
    let web_ratio = 0.4 / 0.01;
    let want = (flange_ratio / (9.0 * eps)).max(web_ratio / (72.0 * eps));
    assert_rel(c.utilization, want, 1e-12, "classification util");
}

#[test]
fn section_classification_s355_reduces_limits() {
    let mut i = input(MemberForces::new(0.0, 0.0, 0.0, 0.0, 0.0));
    i.material.fy = 355.0e6;
    i.material.f = 355.0e6;
    let report = check_member(&i).unwrap();
    let c = check_by_name(&report, "section_classification");
    assert!(c.utilization > 0.0, "S355 should have stricter limits");
}

// ── Compression buckling ───────────────────────────────────────────

#[test]
fn compression_buckling_uses_curve_b() {
    let n = -200e3;
    let report = check_member(&input(MemberForces::new(n, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "axial_compression_buckling");
    assert!(c.utilization > 0.0, "compression must produce a utilisation");
    let iy: f64 = (1.0e-4_f64 / 1.0e-2).sqrt();
    let iz: f64 = (2.0e-5_f64 / 1.0e-2).sqrt();
    let lambda_z = 4.0 / iz;
    let lbar_z = lambda_z / (std::f64::consts::PI * (200.0e9_f64 / 235.0e6).sqrt());
    let alpha: f64 = 0.34;
    let phi = 0.5 * (1.0 + alpha * (lbar_z - 0.2) + lbar_z * lbar_z);
    let chi = 1.0 / (phi + (phi * phi - lbar_z * lbar_z).sqrt());
    let want = (-n) / (chi * 1.0e-2 * 235.0e6);
    assert_rel(c.utilization, want, 1e-10, "compression buckling util");
}

#[test]
fn compression_buckling_inactive_for_tension() {
    let report = check_member(&input(MemberForces::new(100e3, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "axial_compression_buckling");
    assert_eq!(c.utilization, 0.0);
}

// ── LTB ─────────────────────────────────────────────────────────────

#[test]
fn ltb_produces_nonzero_utilisation() {
    let m = 30e3;
    let report = check_member(&input(MemberForces::new(0.0, m, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "lateral_torsional_buckling");
    assert!(c.utilization > 0.0, "LTB must produce a utilisation");
}

#[test]
fn ltb_inactive_without_torsion_constants() {
    let mut i = input(MemberForces::new(0.0, 30e3, 0.0, 0.0, 0.0));
    i.section.j = 0.0;
    i.section.iw = 0.0;
    let report = check_member(&i).unwrap();
    let c = check_by_name(&report, "lateral_torsional_buckling");
    assert_eq!(c.utilization, 0.0);
}

// ── Report assembly ────────────────────────────────────────────────

#[test]
fn report_has_seven_checks() {
    let report = check_member(&input(MemberForces::new(50e3, 20e3, 5e3, 10e3, 5e3))).unwrap();
    assert_eq!(report.checks.len(), 7);
}

#[test]
fn max_utilization_is_the_largest_check() {
    let report = check_member(&input(MemberForces::new(50e3, 20e3, 5e3, 10e3, 5e3))).unwrap();
    let max = report
        .checks
        .iter()
        .map(|c| c.utilization)
        .fold(0.0_f64, f64::max);
    assert_rel(report.max_utilization, max, 1e-15, "max utilisation");
}

#[test]
fn governing_check_is_marked() {
    let report = check_member(&input(MemberForces::new(50e3, 20e3, 5e3, 10e3, 5e3))).unwrap();
    let n_governing = report.checks.iter().filter(|c| c.governing).count();
    assert_eq!(n_governing, 1, "exactly one check must be governing");
}

#[test]
fn zero_forces_produce_zero_force_utilisation() {
    let report = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let force_checks = ["axial_tension", "axial_compression_buckling", "bending_major",
                        "shear", "combined_axial_bending", "lateral_torsional_buckling"];
    for name in force_checks {
        let c = check_by_name(&report, name);
        assert_eq!(c.utilization, 0.0, "{name} should be zero with zero forces");
    }
}

// ── DesignCode dispatch ────────────────────────────────────────────

#[test]
fn en1993_dispatch_produces_en1993_checks() {
    let report = check_member(&input(MemberForces::new(100e3, 0.0, 0.0, 0.0, 0.0))).unwrap();
    let c = check_by_name(&report, "axial_tension");
    assert!(c.detail.contains("EN 1993-1-1"));
}

#[test]
fn gb50017_and_en1993_produce_different_tension() {
    let forces = MemberForces::new(100e3, 0.0, 0.0, 0.0, 0.0);
    let mut gb_mat = material();
    gb_mat.f = 215.0e6;
    let mut gb_input = DesignInput::new(forces, section(), gb_mat, 4.0);
    gb_input.code = DesignCode::Gb50017;
    let gb_report = check_member(&gb_input).unwrap();
    let en_report = check_member(&input(forces)).unwrap();
    let gb_t = check_by_name(&gb_report, "axial_tension");
    let en_t = check_by_name(&en_report, "axial_tension");
    assert!(
        gb_t.utilization > en_t.utilization,
        "GB 50017 (f=215 MPa) should be more conservative than EN 1993 (fyd=235 MPa)"
    );
}
