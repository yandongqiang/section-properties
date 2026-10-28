//! Seismic detailing tests — hand-checkable.

use design_codes::seismic::*;

fn assert_rel(got: f64, want: f64, tolerance: f64, what: &str) {
    let scale = want.abs().max(1.0);
    let error = (got - want).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: got {got:.17e}, want {want:.17e}, relative error {error:.3e}"
    );
}

// ── Seismic section classification (GB 50011 Table 8.3.1) ───────────────

/// For Q235 (`f_y = 235 MPa`), `√(235/f_y) = 1.0`, so the limits are the
/// tabulated values directly.
#[test]
fn seismic_section_q235_grade1_limits() {
    let input = SeismicSectionInput {
        bf: 0.075, // 75 mm
        tf: 0.01,  // 10 mm → b/t = 7.5
        hw: 0.4,   // 400 mm
        tw: 0.01,  // 10 mm → h_w/t_w = 40
        fy: 235.0e6,
    };
    let result = check_seismic_section(&input, SeismicGrade::One);
    // Grade 1: flange limit 9, web limit 72
    // flange: 7.5/9 = 0.8333, web: 40/72 = 0.5556 → max = 0.8333
    assert_rel(result.utilization, 7.5 / 9.0, 1.0e-12, "grade 1 Q235");
    assert!(result.utilization < 1.0, "compact for grade 1");
}

/// A slender section exceeds the grade-1 limit.
#[test]
fn seismic_section_slender_exceeds_grade1() {
    let input = SeismicSectionInput {
        bf: 0.1,   // 100 mm
        tf: 0.008, // 8 mm → b/t = 12.5 > 9
        hw: 0.4,
        tw: 0.01,
        fy: 235.0e6,
    };
    let result = check_seismic_section(&input, SeismicGrade::One);
    assert!(
        result.utilization > 1.0,
        "b/t = 12.5 > 9 should exceed grade 1 limit, got {}",
        result.utilization
    );
}

/// Lower grades have looser limits → lower utilisation for the same section.
#[test]
fn seismic_section_lower_grade_is_less_demanding() {
    let input = SeismicSectionInput {
        bf: 0.1,
        tf: 0.008,
        hw: 0.4,
        tw: 0.006, // h_w/t_w = 66.7
        fy: 235.0e6,
    };
    let util1 = check_seismic_section(&input, SeismicGrade::One).utilization;
    let util2 = check_seismic_section(&input, SeismicGrade::Two).utilization;
    let util3 = check_seismic_section(&input, SeismicGrade::Three).utilization;
    let util4 = check_seismic_section(&input, SeismicGrade::Four).utilization;

    assert!(util1 > util2, "grade 1 > grade 2: {util1} > {util2}");
    assert!(util2 > util3, "grade 2 > grade 3: {util2} > {util3}");
    assert!(util3 > util4, "grade 3 > grade 4: {util3} > {util4}");
}

/// Grade 4 limits equal the non-seismic class-3 limits (15 and 150).
#[test]
fn seismic_section_grade4_equals_non_seismic() {
    let input = SeismicSectionInput {
        bf: 0.075,
        tf: 0.01,
        hw: 0.4,
        tw: 0.01,
        fy: 235.0e6,
    };
    let result = check_seismic_section(&input, SeismicGrade::Four);
    // Same as non-seismic: flange 7.5/15 = 0.5, web 40/150 = 0.2667
    assert_rel(
        result.utilization,
        (7.5_f64 / 15.0).max(40.0 / 150.0),
        1.0e-12,
        "grade 4",
    );
}

/// No flange → web ratio only.
#[test]
fn seismic_section_no_flange() {
    let input = SeismicSectionInput {
        bf: 0.0,
        tf: 0.0,
        hw: 0.4,
        tw: 0.01,
        fy: 235.0e6,
    };
    let result = check_seismic_section(&input, SeismicGrade::One);
    // Web only: 40/72 = 0.5556
    assert_rel(result.utilization, 40.0 / 72.0, 1.0e-12, "web only grade 1");
    assert!(
        result.detail.contains("no flange"),
        "detail must note no flange: {}",
        result.detail
    );
}

/// Higher-strength steel tightens the limits via `√(235/f_y)`.
#[test]
fn seismic_section_higher_steel_tighter_limits() {
    let input_q235 = SeismicSectionInput {
        bf: 0.075,
        tf: 0.01,
        hw: 0.4,
        tw: 0.01,
        fy: 235.0e6,
    };
    let input_q345 = SeismicSectionInput {
        fy: 345.0e6,
        ..input_q235
    };
    let util_q235 = check_seismic_section(&input_q235, SeismicGrade::One).utilization;
    let util_q345 = check_seismic_section(&input_q345, SeismicGrade::One).utilization;
    // √(235/345) < 1 → limits are smaller → utilisation is higher
    assert!(
        util_q345 > util_q235,
        "Q345 should be more demanding: {util_q345} > {util_q235}"
    );
}

// ── Strong column weak beam (GB 50011 8.2.5) ────────────────────────────

/// At the η boundary: `ΣW_c = η·ΣW_b` gives utilisation 1.0.
#[test]
fn strong_column_weak_beam_at_boundary() {
    let input = StrongColumnWeakBeamInput {
        column_capacity: 1.2e6, // Σ(W_pc·f_yc)
        beam_capacity: 1.0e6,   // Σ(W_pb·f_yb)
    };
    // Grade 1: η = 1.2 → 1.2·1e6/1.2e6 = 1.0
    let result = check_strong_column_weak_beam(&input, SeismicGrade::One);
    assert_rel(result.utilization, 1.0, 1.0e-12, "grade 1 at boundary");
}

/// Different grades give different η factors.
#[test]
fn strong_column_weak_beam_eta_by_grade() {
    assert_rel(
        strong_column_factor(SeismicGrade::One),
        1.2,
        1.0e-12,
        "η grade 1",
    );
    assert_rel(
        strong_column_factor(SeismicGrade::Two),
        1.1,
        1.0e-12,
        "η grade 2",
    );
    assert_rel(
        strong_column_factor(SeismicGrade::Three),
        1.0,
        1.0e-12,
        "η grade 3",
    );
    assert_rel(
        strong_column_factor(SeismicGrade::Four),
        1.0,
        1.0e-12,
        "η grade 4",
    );

    let input = StrongColumnWeakBeamInput {
        column_capacity: 1.0e6,
        beam_capacity: 1.0e6,
    };
    let u1 = check_strong_column_weak_beam(&input, SeismicGrade::One).utilization;
    let u2 = check_strong_column_weak_beam(&input, SeismicGrade::Two).utilization;
    let u3 = check_strong_column_weak_beam(&input, SeismicGrade::Three).utilization;

    assert!(u1 > u2, "grade 1 more demanding: {u1} > {u2}");
    assert!(u2 > u3, "grade 2 more demanding: {u2} > {u3}");
}

/// Strong column (large W_c) → low utilisation.
#[test]
fn strong_column_weak_beam_strong_column() {
    let input = StrongColumnWeakBeamInput {
        column_capacity: 10.0e6,
        beam_capacity: 1.0e6,
    };
    let result = check_strong_column_weak_beam(&input, SeismicGrade::One);
    // η·W_b/W_c = 1.2·1e6/10e6 = 0.12
    assert_rel(result.utilization, 0.12, 1.0e-12, "strong column");
    assert!(result.utilization < 1.0, "satisfied");
}

/// Zero column capacity → infinite utilisation (cannot satisfy).
#[test]
fn strong_column_weak_beam_no_column_capacity() {
    let input = StrongColumnWeakBeamInput {
        column_capacity: 0.0,
        beam_capacity: 1.0e6,
    };
    let result = check_strong_column_weak_beam(&input, SeismicGrade::One);
    assert!(
        result.utilization.is_infinite(),
        "zero column capacity → infinite utilisation, got {}",
        result.utilization
    );
    assert!(
        result.detail.contains("no column capacity"),
        "detail must note no column capacity: {}",
        result.detail
    );
}

/// Zero beam capacity → zero utilisation (no demand).
#[test]
fn strong_column_weak_beam_zero_beam() {
    let input = StrongColumnWeakBeamInput {
        column_capacity: 1.0e6,
        beam_capacity: 0.0,
    };
    let result = check_strong_column_weak_beam(&input, SeismicGrade::One);
    assert_eq!(result.utilization, 0.0);
}
