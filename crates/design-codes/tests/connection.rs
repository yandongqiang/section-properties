//! Connection design tests — hand-checkable.
//!
//! Every expected number is either an exact code expression or an
//! independently evaluated constant documented in the test.

use design_codes::SteelMaterial;
use design_codes::connection::*;

fn material() -> SteelMaterial {
    SteelMaterial {
        fy: 235.0e6,
        f: 215.0e6,
        e: 206.0e9,
        g: 79.0e9,
    }
}

fn assert_rel(got: f64, want: f64, tolerance: f64, what: &str) {
    let scale = want.abs().max(1.0);
    let error = (got - want).abs() / scale;
    assert!(
        error <= tolerance,
        "{what}: got {got:.17e}, want {want:.17e}, relative error {error:.3e}"
    );
}

// ── Fillet weld (clause 11.2.2) ─────────────────────────────────────────

/// At capacity, a pure-shear fillet weld gives utilisation 1.0.
///
/// ```text
/// h_e = 0.7·h_f = 0.7·8mm = 5.6mm
/// A   = h_e·l_w = 5.6mm·100mm = 560 mm² = 5.6e-4 m²
/// τ_f = V/A = f_w^f = 0.7·f = 0.7·215 = 150.5 MPa
/// V   = τ_f·A = 150.5e6·5.6e-4 = 84280 N
/// ```
#[test]
fn fillet_weld_pure_shear_at_capacity() {
    let weld = FilletWeld {
        leg_size: 8.0e-3,      // 8 mm
        effective_length: 0.1, // 100 mm
        normal_force: 0.0,
        shear_force: 84280.0, // V = f_w^f · A
    };
    let result = check_fillet_weld(&weld, &material());
    assert_rel(result.utilization, 1.0, 1.0e-10, "pure shear at capacity");
    assert!(result.name == "fillet_weld");
}

/// Pure normal force: `σ_f / (β_f · f_w^f) = 1.0` at capacity.
#[test]
fn fillet_weld_pure_normal_at_capacity() {
    let m = material();
    let fw = fillet_weld_strength(m.f);
    let h_e = 0.7 * 8.0e-3;
    let area = h_e * 0.1;
    // σ_f = β_f · f_w^f → N = β_f · f_w^f · A
    let n = BETA_F * fw * area;

    let weld = FilletWeld {
        leg_size: 8.0e-3,
        effective_length: 0.1,
        normal_force: n,
        shear_force: 0.0,
    };
    let result = check_fillet_weld(&weld, &m);
    assert_rel(result.utilization, 1.0, 1.0e-10, "pure normal at capacity");
}

/// Combined normal + shear: the interaction formula bites.
#[test]
fn fillet_weld_combined_stress() {
    let m = material();
    let fw = fillet_weld_strength(m.f);
    let h_e = 0.7 * 8.0e-3;
    let area = h_e * 0.1;

    // σ_f = 0.6·β_f·f_w^f, τ_f = 0.8·f_w^f
    // util = √((0.6)² + (0.8)²) = √(0.36 + 0.64) = 1.0
    let sigma_f = 0.6 * BETA_F * fw;
    let tau_f = 0.8 * fw;
    let weld = FilletWeld {
        leg_size: 8.0e-3,
        effective_length: 0.1,
        normal_force: sigma_f * area,
        shear_force: tau_f * area,
    };
    let result = check_fillet_weld(&weld, &m);
    assert_rel(
        result.utilization,
        1.0,
        1.0e-10,
        "3-4-5 interaction at capacity",
    );
}

/// Zero forces → zero utilisation.
#[test]
fn fillet_weld_zero_force() {
    let weld = FilletWeld {
        leg_size: 8.0e-3,
        effective_length: 0.1,
        normal_force: 0.0,
        shear_force: 0.0,
    };
    let result = check_fillet_weld(&weld, &material());
    assert_eq!(result.utilization, 0.0);
}

// ── Butt weld (clause 11.2.1) ───────────────────────────────────────────

/// Pure axial at capacity: `σ = f`, `√(σ²) = f`, `f/(1.1·f) = 1/1.1`.
#[test]
fn butt_weld_pure_axial() {
    let m = material();
    let t = 0.01; // 10 mm plate
    let lw = 0.1; // 100 mm
    let n = m.f * t * lw; // σ = N/(t·l_w) = f

    let weld = ButtWeld {
        thickness: t,
        effective_length: lw,
        axial_force: n,
        shear_force: 0.0,
        moment: 0.0,
    };
    let result = check_butt_weld(&weld, &m);
    // σ = f, τ = 0 → √(σ²) = f, capacity = 1.1·f → util = 1/1.1
    assert_rel(result.utilization, 1.0 / 1.1, 1.0e-12, "pure axial");
}

/// Pure shear at capacity: `τ = f/√3`, `√(3τ²) = f`, `f/(1.1·f) = 1/1.1`.
#[test]
fn butt_weld_pure_shear() {
    let m = material();
    let t = 0.01;
    let lw = 0.1;
    // τ = V/(t·l_w) = f/√3 → V = f/√3 · t · l_w
    let v = m.f / 3.0_f64.sqrt() * t * lw;

    let weld = ButtWeld {
        thickness: t,
        effective_length: lw,
        axial_force: 0.0,
        shear_force: v,
        moment: 0.0,
    };
    let result = check_butt_weld(&weld, &m);
    // √(3·(f/√3)²) = √(3·f²/3) = f → util = f/(1.1·f) = 1/1.1
    assert_rel(result.utilization, 1.0 / 1.1, 1.0e-12, "pure shear");
}

/// Combined axial + shear: von Mises at the 1.1·f boundary.
#[test]
fn butt_weld_combined() {
    let m = material();
    let t = 0.01;
    let lw = 0.1;

    // σ = 0.6·f, τ = 0.8·f/√3 → √(σ² + 3τ²) = √(0.36f² + 0.64f²) = f
    let sigma = 0.6 * m.f;
    let tau = 0.8 * m.f / 3.0_f64.sqrt();
    let weld = ButtWeld {
        thickness: t,
        effective_length: lw,
        axial_force: sigma * t * lw,
        shear_force: tau * t * lw,
        moment: 0.0,
    };
    let result = check_butt_weld(&weld, &m);
    assert_rel(result.utilization, 1.0 / 1.1, 1.0e-10, "combined 3-4-5");
}

// ── Friction bolt (clause 12.2.1) ───────────────────────────────────────

/// At capacity: `N_v = k·n_f·μ·P` gives utilisation 1.0.
#[test]
fn frictbolt_at_capacity() {
    let bolt = FrictionBolt {
        n_f: 1.0,                                // single shear
        mu: 0.45,                                // friction coefficient
        pretension: 155.0e3,                     // P = 155 kN (M20 10.9s)
        shear_force: 1.0 * 1.0 * 0.45 * 155.0e3, // k·n_f·μ·P
    };
    let result = check_friction_bolt(&bolt);
    assert_rel(result.utilization, 1.0, 1.0e-12, "at capacity");
    assert_rel(
        result.capacity,
        1.0 * 1.0 * 0.45 * 155.0e3,
        1.0e-12,
        "capacity = k·n_f·μ·P",
    );
}

/// Double shear (`n_f = 2`) doubles the capacity.
#[test]
fn frictbolt_double_shear_doubles_capacity() {
    let single = FrictionBolt {
        n_f: 1.0,
        mu: 0.45,
        pretension: 155.0e3,
        shear_force: 0.0,
    };
    let double = FrictionBolt { n_f: 2.0, ..single };
    let cap_single = check_friction_bolt(&single).capacity;
    let cap_double = check_friction_bolt(&double).capacity;
    assert_rel(cap_double, 2.0 * cap_single, 1.0e-12, "double shear");
}

/// Zero shear → zero utilisation.
#[test]
fn frictbolt_zero_shear() {
    let bolt = FrictionBolt {
        n_f: 1.0,
        mu: 0.45,
        pretension: 155.0e3,
        shear_force: 0.0,
    };
    let result = check_friction_bolt(&bolt);
    assert_eq!(result.utilization, 0.0);
}

// ── Bearing bolt (clause 12.3) ──────────────────────────────────────────

/// Pure shear at capacity: `N_v = N_v^b` gives utilisation 1.0.
#[test]
fn bearing_bolt_pure_shear_at_capacity() {
    let d = 20.0e-3; // M20
    let pi = std::f64::consts::PI;
    let fvb = 310.0e6; // bolt shear strength
    let nvb = 1.0 * (pi * d * d / 4.0) * fvb;

    let bolt = BearingBolt {
        n_v: 1.0,
        diameter: d,
        effective_area: 245.0e-6, // A_e for M20
        shear_force: nvb,
        tension_force: 0.0,
        shear_strength: fvb,
        tension_strength: 420.0e6,
    };
    let result = check_bearing_bolt(&bolt);
    assert_rel(result.utilization, 1.0, 1.0e-12, "pure shear at capacity");
}

/// Pure tension at capacity: `N_t = N_t^b` gives utilisation 1.0.
#[test]
fn bearing_bolt_pure_tension_at_capacity() {
    let ae = 245.0e-6; // A_e for M20
    let ftb = 420.0e6;
    let ntb = ae * ftb;

    let bolt = BearingBolt {
        n_v: 1.0,
        diameter: 20.0e-3,
        effective_area: ae,
        shear_force: 0.0,
        tension_force: ntb,
        shear_strength: 310.0e6,
        tension_strength: ftb,
    };
    let result = check_bearing_bolt(&bolt);
    assert_rel(result.utilization, 1.0, 1.0e-12, "pure tension at capacity");
}

/// Combined shear + tension: 3-4-5 interaction at unity.
#[test]
fn bearing_bolt_combined_3_4_5() {
    let d = 20.0e-3;
    let pi = std::f64::consts::PI;
    let fvb = 310.0e6;
    let ftb = 420.0e6;
    let ae = 245.0e-6;
    let nvb = 1.0 * (pi * d * d / 4.0) * fvb;
    let ntb = ae * ftb;

    // N_v/N_v^b = 0.6, N_t/N_t^b = 0.8 → √(0.36 + 0.64) = 1.0
    let bolt = BearingBolt {
        n_v: 1.0,
        diameter: d,
        effective_area: ae,
        shear_force: 0.6 * nvb,
        tension_force: 0.8 * ntb,
        shear_strength: fvb,
        tension_strength: ftb,
    };
    let result = check_bearing_bolt(&bolt);
    assert_rel(result.utilization, 1.0, 1.0e-12, "3-4-5 combined");
}

/// Zero forces → zero utilisation.
#[test]
fn bearing_bolt_zero_force() {
    let bolt = BearingBolt {
        n_v: 1.0,
        diameter: 20.0e-3,
        effective_area: 245.0e-6,
        shear_force: 0.0,
        tension_force: 0.0,
        shear_strength: 310.0e6,
        tension_strength: 420.0e6,
    };
    let result = check_bearing_bolt(&bolt);
    assert_eq!(result.utilization, 0.0);
}
