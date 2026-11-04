//! AISC 360-22 subset: hand-checkable tests for LRFD and ASD.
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

fn input_lrfd(forces: MemberForces) -> DesignInput {
    let mut i = DesignInput::new(forces, section(), material(), 4.0);
    i.code = DesignCode::Aisc360Lrfd;
    i
}

fn input_asd(forces: MemberForces) -> DesignInput {
    let mut i = DesignInput::new(forces, section(), material(), 4.0);
    i.code = DesignCode::Aisc360Asd;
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
fn lrfd_axial_tension() {
    let forces = MemberForces::new(1.0e6, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "axial_tension");
    // φ_t·F_y·A_g = 0.90·235e6·0.01 = 2.115e6
    let want = 0.90 * 235.0e6 * 1.0e-2;
    assert_rel(c.capacity, want, 1e-12, "LRFD tension capacity");
    assert_rel(c.utilization, 1.0e6 / want, 1e-12, "LRFD tension utilization");
}

#[test]
fn asd_axial_tension() {
    let forces = MemberForces::new(1.0e6, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_asd(forces)).unwrap();
    let c = check_by_name(&report, "axial_tension");
    // F_y·A_g / Ω_t = 235e6·0.01 / 1.67
    let want = 235.0e6 * 1.0e-2 / 1.67;
    assert_rel(c.capacity, want, 1e-12, "ASD tension capacity");
    assert_rel(c.utilization, 1.0e6 / want, 1e-12, "ASD tension utilization");
}

#[test]
fn tension_inactive_under_compression() {
    let forces = MemberForces::new(-1.0e6, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "axial_tension");
    assert_rel(c.utilization, 0.0, 1e-12, "tension under compression");
}

// ── Axial compression ──────────────────────────────────────────────

#[test]
fn lrfd_axial_compression() {
    let forces = MemberForces::new(-1.0e6, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "axial_compression");
    // r_z = sqrt(I_z/A) = sqrt(2e-5/1e-2) = 0.04472 m (governing)
    // KL/r = 4.0 / 0.04472 = 89.44
    // F_e = π²·E / (KL/r)² = π²·200e9 / 89.44²
    let r_z = ((2.0e-5_f64) / 1.0e-2).sqrt();
    let kl_r = 4.0 / r_z;
    let fe = std::f64::consts::PI.powi(2) * 200.0e9 / (kl_r * kl_r);
    // KL/r = 89.44 < 4.71·sqrt(E/Fy) = 137.4 → inelastic
    let fcr = 0.658_f64.powf(235.0e6 / fe) * 235.0e6;
    let want = 0.90 * fcr * 1.0e-2;
    assert_rel(c.capacity, want, 1e-10, "LRFD compression capacity");
    assert_rel(c.utilization, 1.0e6 / want, 1e-10, "LRFD compression utilization");
}

#[test]
fn asd_axial_compression() {
    let forces = MemberForces::new(-1.0e6, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_asd(forces)).unwrap();
    let c = check_by_name(&report, "axial_compression");
    let r_z = ((2.0e-5_f64) / 1.0e-2).sqrt();
    let kl_r = 4.0 / r_z;
    let fe = std::f64::consts::PI.powi(2) * 200.0e9 / (kl_r * kl_r);
    let fcr = 0.658_f64.powf(235.0e6 / fe) * 235.0e6;
    let want = fcr * 1.0e-2 / 1.67;
    assert_rel(c.capacity, want, 1e-10, "ASD compression capacity");
}

// ── Flexure ────────────────────────────────────────────────────────

#[test]
fn lrfd_flexure_major() {
    let forces = MemberForces::new(0.0, 1.0e5, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "flexure_major");
    // φ_b·F_y·W_y = 0.90·235e6·1e-3 = 211500
    let want = 0.90 * 235.0e6 * 1.0e-3;
    assert_rel(c.capacity, want, 1e-12, "LRFD flexure capacity");
    assert_rel(c.utilization, 1.0e5 / want, 1e-12, "LRFD flexure utilization");
}

#[test]
fn asd_flexure_major() {
    let forces = MemberForces::new(0.0, 1.0e5, 0.0, 0.0, 0.0);
    let report = check_member(&input_asd(forces)).unwrap();
    let c = check_by_name(&report, "flexure_major");
    // F_y·W_y / Ω_b = 235e6·1e-3 / 1.67
    let want = 235.0e6 * 1.0e-3 / 1.67;
    assert_rel(c.capacity, want, 1e-12, "ASD flexure capacity");
}

#[test]
fn lrfd_flexure_minor() {
    let forces = MemberForces::new(0.0, 0.0, 5.0e3, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "flexure_minor");
    // φ_b·F_y·W_z = 0.90·235e6·2e-4
    let want = 0.90 * 235.0e6 * 2.0e-4;
    assert_rel(c.capacity, want, 1e-12, "LRFD minor flexure capacity");
    assert_rel(c.utilization, 5.0e3 / want, 1e-12, "LRFD minor flexure utilization");
}

// ── Shear ──────────────────────────────────────────────────────────

#[test]
fn lrfd_shear() {
    let forces = MemberForces::new(0.0, 0.0, 0.0, 2.0e5, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "shear");
    // A_w = h_w·t_w = 0.4·0.01 = 0.004
    // φ_v·0.6·F_y·A_w = 1.00·0.6·235e6·0.004 = 564000
    let want = 1.00 * 0.6 * 235.0e6 * 0.4 * 0.01;
    assert_rel(c.capacity, want, 1e-12, "LRFD shear capacity");
    assert_rel(c.utilization, 2.0e5 / want, 1e-12, "LRFD shear utilization");
}

#[test]
fn asd_shear() {
    let forces = MemberForces::new(0.0, 0.0, 0.0, 2.0e5, 0.0);
    let report = check_member(&input_asd(forces)).unwrap();
    let c = check_by_name(&report, "shear");
    // 0.6·F_y·A_w / Ω_v = 0.6·235e6·0.004 / 1.50
    let want = 0.6 * 235.0e6 * 0.4 * 0.01 / 1.50;
    assert_rel(c.capacity, want, 1e-12, "ASD shear capacity");
}

// ── H1-1 Interaction ───────────────────────────────────────────────

#[test]
fn lrfd_combined_high_axial() {
    // P_r/P_c ≥ 0.2 → uses first form of H1-1
    let forces = MemberForces::new(-1.5e6, 5.0e4, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "combined_axial_bending");
    assert!(c.utilization > 0.0, "interaction should be positive");
    assert!(
        c.detail.contains("≥ 0.2"),
        "should use high-axial form, got: {}",
        c.detail
    );
}

#[test]
fn lrfd_combined_low_axial() {
    // P_r/P_c < 0.2 → uses second form of H1-1
    let forces = MemberForces::new(-1.0e5, 5.0e4, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    let c = check_by_name(&report, "combined_axial_bending");
    assert!(c.utilization > 0.0, "interaction should be positive");
    assert!(
        c.detail.contains("< 0.2"),
        "should use low-axial form, got: {}",
        c.detail
    );
}

// ── Zero forces ────────────────────────────────────────────────────

#[test]
fn zero_forces_produce_zero_utilization() {
    let forces = MemberForces::new(0.0, 0.0, 0.0, 0.0, 0.0);
    let report = check_member(&input_lrfd(forces)).unwrap();
    assert_rel(report.max_utilization, 0.0, 1e-12, "zero-force utilization");
    assert!(report.governing.is_none(), "no governing check at zero load");
}

// ── LRFD vs ASD consistency ────────────────────────────────────────

#[test]
fn lrfd_and_asd_have_same_checks() {
    let forces = MemberForces::new(5.0e5, 3.0e4, 1.0e4, 1.0e5, 5.0e4);
    let lrfd = check_member(&input_lrfd(forces)).unwrap();
    let asd = check_member(&input_asd(forces)).unwrap();
    let lrfd_names: Vec<&str> = lrfd.checks.iter().map(|c| c.name).collect();
    let asd_names: Vec<&str> = asd.checks.iter().map(|c| c.name).collect();
    assert_eq!(lrfd_names, asd_names, "LRFD and ASD should have same check names");
}

#[test]
fn lrfd_more_economical_than_asd() {
    // For the same factored load, LRFD capacity (φ) is typically higher
    // than ASD capacity (1/Ω), so LRFD utilization should be lower.
    // φ_t = 0.90 vs 1/Ω_t = 1/1.67 = 0.599 → LRFD has 50% more capacity.
    let forces = MemberForces::new(1.0e6, 0.0, 0.0, 0.0, 0.0);
    let lrfd = check_member(&input_lrfd(forces)).unwrap();
    let asd = check_member(&input_asd(forces)).unwrap();
    let lrfd_t = check_by_name(&lrfd, "axial_tension");
    let asd_t = check_by_name(&asd, "axial_tension");
    assert!(
        lrfd_t.utilization < asd_t.utilization,
        "LRFD util {:.4} should be < ASD util {:.4} for same load",
        lrfd_t.utilization,
        asd_t.utilization
    );
}

// ── Display ────────────────────────────────────────────────────────

#[test]
fn display_labels() {
    assert_eq!(
        DesignCode::Aisc360Lrfd.to_string(),
        "AISC 360-22 LRFD"
    );
    assert_eq!(
        DesignCode::Aisc360Asd.to_string(),
        "AISC 360-22 ASD"
    );
}
