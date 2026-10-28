//! GB 50017 subset: hand-checkable tests.
//!
//! Every expected number below is either an exact code expression
//! (`N = A f`) or an independently evaluated constant documented in the test.

use design_codes::gb50017::{
    SHEAR_STRENGTH_RATIO, TABLE_4_4_1, buckling_coefficient, normalized_slenderness,
    overall_stability_coefficient, radius_of_gyration, shear_strength, slenderness,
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
        // Static moments: a plausible pair for this (synthetic) section — the
        // tests that care about `"S"` build their own section explicitly.
        sy: 5.0e-4,
        sz: 2.0e-4,
        tw: 0.01,
        hw: 0.4,
        // Flange and torsion constants for the new checks: plausible values
        // for an I-section with b_f = 75 mm, t_f = 10 mm.
        bf: 0.075,
        tf: 0.01,
        j: 1.0e-7,
        iw: 1.0e-8,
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
        5.0e5,    // mm³  -> 5.0e-4 m³  (S_y)
        2.0e5,    // mm³  -> 2.0e-4 m³  (S_z)
        10.0,     // mm   -> 1.0e-2 m
        400.0,    // mm   -> 4.0e-1 m
        75.0,     // mm   -> 7.5e-2 m   (b_f)
        10.0,     // mm   -> 1.0e-2 m   (t_f)
        1.0e4,    // mm⁴  -> 1.0e-8 m⁴  (J)
        1.0e4,    // mm⁶  -> 1.0e-14 m⁶ (I_w)
    )
    .to_si();

    let si = SteelSection {
        area: 1.0e-2,
        area_net: 9.0e-3,
        wy: 1.0e-3,
        wz: 2.0e-4,
        iy: 1.0e-4,
        iz: 2.0e-5,
        sy: 5.0e-4,
        sz: 2.0e-4,
        tw: 1.0e-2,
        hw: 4.0e-1,
        bf: 7.5e-2,
        tf: 1.0e-2,
        j: 1.0e-8,
        iw: 1.0e-14,
    };

    for (got, want, what) in [
        (from_mm.area, si.area, "area"),
        (from_mm.area_net, si.area_net, "area_net"),
        (from_mm.wy, si.wy, "wy"),
        (from_mm.wz, si.wz, "wz"),
        (from_mm.iy, si.iy, "iy"),
        (from_mm.iz, si.iz, "iz"),
        (from_mm.sy, si.sy, "sy"),
        (from_mm.sz, si.sz, "sz"),
        (from_mm.tw, si.tw, "tw"),
        (from_mm.hw, si.hw, "hw"),
        (from_mm.bf, si.bf, "bf"),
        (from_mm.tf, si.tf, "tf"),
        (from_mm.j, si.j, "j"),
        (from_mm.iw, si.iw, "iw"),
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

    // Clause 6.1.3 is the peak stress `τ = V·S/(I·t_w)`, so capacity is the
    // shear force at which `τ` reaches `f_v`: `V = f_v·I·t_w/S`.
    let shear_force = shear_strength(f) * s.iy * s.tw / s.sy;
    let shear = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, shear_force, 0.0))).unwrap();
    assert_rel(
        check_named(&shear, "shear").utilization,
        1.0,
        1.0e-12,
        "V = f_v I t_w / S",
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
        "V = 0.5 f_v I t_w / S",
    );
}

/// Clause 6.1.3's peak form at capacity: `V = f_v·I·t_w/S` is exactly 1.0, and
/// half of it is exactly 0.5.
///
/// The old form this replaced was `V/(A_w·f_v)`, i.e. the *average* web
/// stress; it is gone, so this is the only shear number the crate produces.
#[test]
fn peak_shear_at_capacity_is_unity() {
    let f = material().f;
    let fv = shear_strength(f);
    let s = section();

    let shear_util = |v: f64| {
        let report = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, v, 0.0))).unwrap();
        let c = check_named(&report, "shear");
        // `demand`/`capacity` are the stress inequality's two sides: τ and f_v.
        assert_rel(c.demand, v * s.sy / (s.iy * s.tw), 1.0e-12, "demand is τ");
        assert_rel(c.capacity, fv, 1.0e-12, "capacity is f_v");
        c.utilization
    };

    let at_capacity = fv * s.iy * s.tw / s.sy;
    assert_rel(shear_util(at_capacity), 1.0, 1.0e-12, "V = f_v I t_w / S");
    assert_rel(shear_util(0.5 * at_capacity), 0.5, 1.0e-12, "half capacity");
    assert_rel(shear_util(0.0), 0.0, 1.0e-12, "no shear");
    // Scaling is exactly linear, because the form is homogeneous in V.
    assert_rel(
        shear_util(2.0 * at_capacity),
        2.0,
        1.0e-12,
        "twice capacity",
    );
}

/// For a **solid rectangle**, clause 6.1.3's peak is the classic `τ = 1.5·V/A`.
///
/// This **changes the number this crate used to report for a rectangle** by a
/// factor of exactly 1.5, and in the direction of safety: the old form
/// `V/(A_w·f_v)` with `A_w = A` reported the *average* stress `V/A`, which is
/// the wrong form and understated the peak by a third. The closed form is
/// shape-independent, so no geometry integration is involved:
///
/// ```text
/// S = b·h²/8      I = b·h³/12      t_w = b
/// τ = V·S/(I·t_w) = V·(b·h²/8) / (b·h³/12 · b) = 12V/(8·b·h) = 1.5·V/A
/// ```
#[test]
fn rectangle_uses_the_three_halves_factor() {
    let (b, h) = (0.1_f64, 0.2_f64);
    let rectangle = SteelSection {
        area: b * h,
        area_net: b * h,
        wy: b * h * h / 6.0,
        wz: h * b * b / 6.0,
        iy: b * h * h * h / 12.0,
        iz: h * b * b * b / 12.0,
        sy: b * h * h / 8.0,
        sz: h * b * b / 8.0,
        // The whole solid section is the web: h_w = h, t_w = b.
        hw: h,
        tw: b,
        // A solid rectangle has no flanges; J is small but positive, Iw = 0.
        bf: 0.0,
        tf: 0.0,
        j: b * b * b * h / 3.0 * (1.0 - 0.63 * b / h),
        iw: 0.0,
    };
    let f = material().f;
    let fv = shear_strength(f);

    for v in [1.0e3, 5.0e4, 2.5e5] {
        let report = check_member(&DesignInput::new(
            MemberForces::new(0.0, 0.0, 0.0, v, 0.0),
            rectangle,
            material(),
            4.0,
        ))
        .unwrap();
        let shear = check_named(&report, "shear");
        // τ = 1.5·V/A exactly.
        assert_rel(shear.demand, 1.5 * v / (b * h), 1.0e-12, "τ = 1.5 V/A");
        assert_rel(
            shear.utilization,
            1.5 * v / ((b * h) * fv),
            1.0e-12,
            "utilisation",
        );
    }

    // The old average form, for the record: it was exactly 1/1.5 of the peak.
    let v = 5.0e4;
    let average_form = v / (rectangle.web_area() * fv);
    let peak_form = 1.5 * v / ((b * h) * fv);
    assert_rel(peak_form / average_form, 1.5, 1.0e-12, "peak / average");
    assert_eq!(rectangle.web_area(), b * h, "A_w = A for a solid rectangle");
}

/// `f_v = 0.58 f` is the crate's **assumption**; GB 50017-2017 Table 4.4.1
/// tabulates `f_v` in its own column and the two are not equal.
///
/// This test is the audit trail for [`SHEAR_STRENGTH_RATIO`]: it fails if the
/// transcription drifts, if the residual grows past the documented bound, or if
/// the reasoning in that constant's docs ("above the tabulated value in 18 of
/// the 21 rows, by at most 1.94 %") stops being true.
#[test]
fn tabulated_shear_strengths_bound_the_058_assumption() {
    assert_eq!(TABLE_4_4_1.len(), 21, "Table 4.4.1 row count");

    let mut above = 0usize;
    let mut worst_above = 0.0_f64;
    let mut worst_below = 0.0_f64;
    for (grade, _, _, f, fv) in TABLE_4_4_1 {
        let deviation = (SHEAR_STRENGTH_RATIO * f - fv) / fv;
        if deviation > 0.0 {
            above += 1;
            worst_above = worst_above.max(deviation);
        } else {
            worst_below = worst_below.min(deviation);
        }
        assert!(
            deviation.abs() <= 0.02,
            "{grade}: 0.58·{f} = {:.1} vs tabulated f_v {fv} deviates {:.3}%",
            SHEAR_STRENGTH_RATIO * f,
            deviation * 100.0
        );
    }
    assert_eq!(
        above, 18,
        "0.58f is above the tabulated f_v in 18 of 21 rows"
    );
    assert_rel(worst_above, 0.0193939393939393, 1.0e-9, "worst above");
    assert_rel(worst_below, -0.00916666666666667, 1.0e-9, "worst below");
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
///   `S_y = 8.0e-4 m³`, `S_z = 2.0e-4 m³`, `h_w = 0.4 m`, `t_w = 0.01 m`.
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
/// τ   = V·S_y/(I_y·t_w) = 2e5·5e-4 / (1e-4·1e-2) = 100e6 Pa
/// τ_c = f_v = 0.58·215e6 = 124.7e6 Pa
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
        sy: 5.0e-4,
        sz: 2.0e-4,
        tw: 0.01,
        hw: 0.4,
        bf: 0.075,
        tf: 0.01,
        j: 1.0e-7,
        iw: 1.0e-8,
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
    assert_rel(shear.capacity, 124_700_000.0, 1.0e-12, "f_v = 0.58 f");
    assert_rel(shear.demand, 100_000_000.0, 1.0e-12, "τ = V·S_y/(I_y·t_w)");
    assert_rel(
        shear.utilization,
        0.8019246190858059,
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
        0.8019246190858059,
        1.0e-12,
        "max utilisation",
    );
    assert_eq!(
        report.checks[report.governing.unwrap()].name,
        // Moved from `axial_compression_buckling`: with clause 6.1.3's peak
        // form the shear utilisation (0.802) now exceeds the compression one
        // (0.676) for these forces.
        "shear"
    );
}

#[test]
fn zero_forces_give_zero_utilization() {
    let report = check_member(&input(MemberForces::default())).unwrap();
    assert_eq!(report.checks.len(), 9);
    // `local_buckling` is a section-property check (width-to-thickness ratio),
    // not force-dependent, so it has a non-zero utilisation even at zero force.
    // All force-dependent checks must be zero.
    for check in &report.checks {
        if check.name == "local_buckling" {
            assert!(check.utilization > 0.0, "local_buckling should be non-zero");
        } else {
            assert_eq!(check.utilization, 0.0, "{} is not zero", check.name);
            assert!(check.demand == 0.0 || check.demand.is_infinite());
        }
        assert!(check.capacity > 0.0 && check.capacity.is_finite());
    }
    // The governing check is `local_buckling` — the only non-zero one.
    assert_eq!(
        report.max_utilization,
        check_named(&report, "local_buckling").utilization
    );
    assert!(report.governing.is_some());
    assert_eq!(report.checks.iter().filter(|c| c.governing).count(), 1);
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
    // The governing check is the `shear` one for these forces: the peak form
    // (`V·S/(I·t_w)`) is a real stress check and, on this fixture, it is the
    // most demanding one.  This assertion moved from
    // `axial_compression_buckling` when the shear check moved from the average
    // web stress to clause 6.1.3's peak — the flag still marks the maximum.
    assert_eq!(
        report.checks[index].name, "shear",
        "the governing check must be the one with the largest utilisation"
    );
    assert_eq!(
        report.checks.iter().filter(|c| c.governing).count(),
        1,
        "exactly one check may be marked governing"
    );
}

/// The crate has no way to compute an unimplemented limit state, but it does
/// expose the request flags. They must fail loudly, never return a silent pass.
#[test]
fn unimplemented_limit_state_error_is_informative() {
    let error = DesignError::UnimplementedLimitState {
        limit_state: "fatigue",
    };
    assert!(error.to_string().contains("not implemented"));
    assert!(error.to_string().contains("fatigue"));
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

// ── Local buckling / section classification (clause 5.4) ───────────────

/// For Q235 (`f_y = 235 MPa`), `√(235/f_y) = 1.0`, so the class-3 limits are
/// exactly `15` for the flange and `150` for the web.
#[test]
fn local_buckling_classifies_q235_section() {
    let report = check_member(&input(MemberForces::default())).unwrap();
    let lb = check_named(&report, "local_buckling");

    // Flange: b_f/t_f = 0.075/0.01 = 7.5, limit 15 → 0.5
    // Web: h_w/t_w = 0.4/0.01 = 40, limit 150 → 0.2667
    // max = 0.5 → class 1 (both within class-1 limits: 9 and 65)
    let flange_util: f64 = 7.5 / 15.0;
    let web_util: f64 = 40.0 / 150.0;
    assert_rel(
        lb.utilization,
        flange_util.max(web_util),
        1.0e-12,
        "local_buckling util",
    );
    assert!(lb.utilization < 1.0, "section is compact");
}

/// A slender web (`h_w/t_w > 150`) makes the section class 4.
#[test]
fn local_buckling_detects_slender_web() {
    let s = SteelSection {
        hw: 0.4,
        tw: 0.002, // h_w/t_w = 200 > 150 → class 4
        ..section()
    };
    let report = check_member(&DesignInput::new(
        MemberForces::default(),
        s,
        material(),
        4.0,
    ))
    .unwrap();
    let lb = check_named(&report, "local_buckling");
    assert!(
        lb.utilization > 1.0,
        "slender web must exceed 1.0, got {}",
        lb.utilization
    );
    assert!(
        lb.detail.contains("class 4"),
        "detail must report class 4: {}",
        lb.detail
    );
}

/// A section with no flanges (`b_f = 0`) checks the web ratio only.
#[test]
fn local_buckling_no_flange_checks_web_only() {
    let s = SteelSection {
        bf: 0.0,
        tf: 0.0,
        ..section()
    };
    let report = check_member(&DesignInput::new(
        MemberForces::default(),
        s,
        material(),
        4.0,
    ))
    .unwrap();
    let lb = check_named(&report, "local_buckling");
    // Web only: h_w/t_w = 40, limit 150 → 0.2667
    assert_rel(lb.utilization, 40.0 / 150.0, 1.0e-12, "web-only util");
    assert!(
        lb.detail.contains("no flange"),
        "detail must note no flange: {}",
        lb.detail
    );
}

// ── Lateral-torsional buckling (clause 6.2 + App. B) ───────────────────

/// `φ_b` follows the three-branch piecewise formula of Appendix B.
#[test]
fn overall_stability_coefficient_three_branches() {
    // λ_b ≤ 0.6 → φ_b = 1.0
    assert_rel(overall_stability_coefficient(0.0), 1.0, 1.0e-12, "λ_b = 0");
    assert_rel(
        overall_stability_coefficient(0.6),
        1.0,
        1.0e-12,
        "λ_b = 0.6",
    );

    // 0.6 < λ_b ≤ 1.0 → φ_b = 1.07 − 0.282/λ_b
    let phi_08 = overall_stability_coefficient(0.8);
    assert_rel(phi_08, 1.07 - 0.282 / 0.8, 1.0e-12, "λ_b = 0.8");
    assert!(phi_08 < 1.0, "φ_b < 1.0 in the transition branch");

    // λ_b > 1.0 → φ_b = 1/λ_b²
    let phi_2 = overall_stability_coefficient(2.0);
    assert_rel(phi_2, 1.0 / 4.0, 1.0e-12, "λ_b = 2.0");
}

/// When `J = 0`, the LTB check is inactive (zero utilisation).
#[test]
fn ltb_inactive_without_torsion_constant() {
    let s = SteelSection {
        j: 0.0,
        ..section()
    };
    let report = check_member(&DesignInput::new(
        MemberForces::new(0.0, 1.0e4, 0.0, 0.0, 0.0),
        s,
        material(),
        4.0,
    ))
    .unwrap();
    let ltb = check_named(&report, "lateral_torsional_buckling");
    assert_eq!(ltb.utilization, 0.0, "LTB must be inactive when J = 0");
    assert!(
        ltb.detail.contains("inactive"),
        "detail must say inactive: {}",
        ltb.detail
    );
}

/// A beam with moment at capacity: `M = φ_b · W_y · f` gives utilisation 1.0.
#[test]
fn ltb_at_capacity_is_unity() {
    let s = section();
    let m = material();
    let l = 4.0;

    // Compute M_cr and φ_b for this section and length.
    let pi2 = std::f64::consts::PI * std::f64::consts::PI;
    let e_iy = m.e * s.iy;
    let g_j = m.g * s.j;
    let m_cr = (pi2 * e_iy / (l * l)) * (s.iw / s.iy + l * l * g_j / (pi2 * e_iy)).sqrt();
    let lambda_b = (1.05 * s.wy * m.fy / m_cr).sqrt();
    let phi_b = overall_stability_coefficient(lambda_b);

    let m_at_capacity = phi_b * s.wy * m.f;
    let report = check_member(&DesignInput::new(
        MemberForces::new(0.0, m_at_capacity, 0.0, 0.0, 0.0),
        s,
        m,
        l,
    ))
    .unwrap();
    let ltb = check_named(&report, "lateral_torsional_buckling");
    assert_rel(ltb.utilization, 1.0, 1.0e-10, "M = φ_b W_y f");
}

// ── Web shear buckling (clause 6.4) ────────────────────────────────────

/// For a compact web (`h_w/t_w` small), `τ_cr ≫ f_v` and the 6.1.3 check
/// governs — the buckling utilisation is well below 1.0.
#[test]
fn web_shear_buckling_compact_web_is_not_critical() {
    let report = check_member(&input(MemberForces::new(0.0, 0.0, 0.0, 2.0e5, 0.0))).unwrap();
    let shear = check_named(&report, "shear");
    let buckling = check_named(&report, "web_shear_buckling");
    assert!(
        buckling.utilization < shear.utilization,
        "compact web: buckling ({}) should be less critical than shear ({})",
        buckling.utilization,
        shear.utilization
    );
}

/// With no stiffeners, `k_v = 5.34`; with stiffeners at `a = h_w`, `k_v = 9.34`.
#[test]
fn web_shear_buckling_stiffeners_increase_capacity() {
    let forces = MemberForces::new(0.0, 0.0, 0.0, 2.0e5, 0.0);
    let no_stiff = check_member(&input(forces)).unwrap();
    let no_stiff_util = check_named(&no_stiff, "web_shear_buckling").utilization;

    let mut stiffened = input(forces);
    stiffened.stiffener_spacing = section().hw; // a = h_w → a/h_w = 1.0
    let with_stiff = check_member(&stiffened).unwrap();
    let with_stiff_util = check_named(&with_stiff, "web_shear_buckling").utilization;

    assert!(
        with_stiff_util < no_stiff_util,
        "stiffeners must reduce buckling utilisation: {} < {}",
        with_stiff_util,
        no_stiff_util
    );
}

// ── Second-order stability (clause 8.2) ────────────────────────────────

/// Tension (`N > 0`) → no second-order effect → check is inactive (zero).
#[test]
fn second_order_inactive_for_tension() {
    let report = check_member(&input(MemberForces::new(1.0e6, 1.0e4, 0.0, 0.0, 0.0))).unwrap();
    let so = check_named(&report, "second_order_stability");
    assert_eq!(so.utilization, 0.0, "tension: no second-order effect");
    assert!(
        so.detail.contains("tension"),
        "detail must say tension: {}",
        so.detail
    );
}

/// Compression with `|N| → N_cr` makes the amplification diverge.
#[test]
fn second_order_amplifies_compression_moments() {
    let s = section();
    let m = material();
    let pi2 = std::f64::consts::PI * std::f64::consts::PI;

    // N_cr about the weaker axis (z): π²EI_z/L²
    let n_cr_z = pi2 * m.e * s.iz / (4.0 * 4.0);
    let n_cr_y = pi2 * m.e * s.iy / (4.0 * 4.0);
    let n_cr = n_cr_y.min(n_cr_z);

    // At 50 % of N_cr, α = 1/(1-0.5) = 2.0
    let n_half = -0.5 * n_cr;
    let report_half = check_member(&DesignInput::new(
        MemberForces::new(n_half, 1.0e3, 0.0, 0.0, 0.0),
        s,
        m,
        4.0,
    ))
    .unwrap();
    let so_half = check_named(&report_half, "second_order_stability");
    assert!(
        so_half.utilization > 0.0,
        "compression: second-order active"
    );
    assert!(
        so_half.detail.contains("α ="),
        "detail must show α: {}",
        so_half.detail
    );

    // At 80 % of N_cr, α = 1/(1-0.8) = 5.0 — more amplification
    let n_80 = -0.8 * n_cr;
    let report_80 = check_member(&DesignInput::new(
        MemberForces::new(n_80, 1.0e3, 0.0, 0.0, 0.0),
        s,
        m,
        4.0,
    ))
    .unwrap();
    let so_80 = check_named(&report_80, "second_order_stability");
    assert!(
        so_80.utilization > so_half.utilization,
        "higher N/N_cr → more amplification: {} > {}",
        so_80.utilization,
        so_half.utilization
    );
}

/// `|N| ≥ N_cr` → unstable → utilisation is infinite.
#[test]
fn second_order_unstable_at_euler_load() {
    let s = section();
    let m = material();
    let pi2 = std::f64::consts::PI * std::f64::consts::PI;
    let n_cr = (pi2 * m.e * s.iy / (4.0 * 4.0)).min(pi2 * m.e * s.iz / (4.0 * 4.0));

    let report = check_member(&DesignInput::new(
        MemberForces::new(-n_cr, 0.0, 0.0, 0.0, 0.0),
        s,
        m,
        4.0,
    ))
    .unwrap();
    let so = check_named(&report, "second_order_stability");
    assert!(
        so.utilization.is_infinite(),
        "at N_cr the member is unstable, got {}",
        so.utilization
    );
    assert!(
        so.detail.contains("unstable"),
        "detail must say unstable: {}",
        so.detail
    );
}
