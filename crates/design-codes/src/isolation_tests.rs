use super::*;

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn device_kind_labels() {
    assert_eq!(DeviceKind::ALL.len(), 4);
    assert_eq!(DeviceKind::LeadRubber.label(), "铅芯橡胶支座");
    assert_eq!(DeviceKind::FrictionPendulum.label(), "摩擦摆支座");
    assert_eq!(DeviceKind::ViscousDamper.label(), "黏滞阻尼器");
    assert_eq!(DeviceKind::MetallicDamper.label(), "金属阻尼器");
}

#[test]
fn lrb_equivalent_linearisation_hand_calc() {
    // Default LRB: k1=11e6, k2=1e6, Qd=100e3, Dy=0.01.  At D=0.2:
    // K_eff = 1e6 + 100e3/0.2 = 1.5e6; F = 300e3;
    // ζ = 2·100e3·0.19/(π·1.5e6·0.04) = 38000/188495.6 ≈ 0.20162;
    // E = 4·100e3·0.19 = 76000; period factor sqrt(11/1.5) ≈ 2.708.
    let p = DeviceParams::default();
    let r = device_response(&p, 0.2, 0.0);
    close(r.k_eff, 1.5e6, 1.0);
    close(r.force_at_d, 300.0e3, 1.0);
    close(r.zeta_eff, 0.20162, 1.0e-4);
    close(r.energy_per_cycle, 76.0e3, 1.0);
    close(r.period_factor, 2.70801, 1.0e-4);
    // Sign of d is ignored.
    close(device_response(&p, -0.2, 0.0).k_eff, 1.5e6, 1.0);
}

#[test]
fn lrb_elastic_below_yield() {
    // D=0.005 < Dy=0.01: K_eff = k1, no hysteretic damping / energy.
    let p = DeviceParams::default();
    let r = device_response(&p, 0.005, 0.0);
    close(r.k_eff, 11.0e6, 1.0);
    close(r.force_at_d, 55.0e3, 1.0);
    close(r.zeta_eff, 0.0, 1.0e-12);
    close(r.energy_per_cycle, 0.0, 1.0e-12);
    close(r.period_factor, 1.0, 1.0e-12);
}

#[test]
fn bilinear_backbone_force() {
    let p = DeviceParams::default();
    close(bilinear_force(&p, 0.005), 55.0e3, 1.0); // k1·d
    // k1·Dy + k2·(0.2−0.01) = 110e3 + 190e3 = 300e3 (= K_eff·D, consistent Qd).
    close(bilinear_force(&p, 0.2), 300.0e3, 1.0);
    close(bilinear_force(&p, -0.2), -300.0e3, 1.0);
    close(bilinear_force(&p, 0.0), 0.0, 1.0e-12);
}

#[test]
fn metallic_damper_bilinear() {
    // k1=50e6, k2=2.5e6, Qd=475e3=(k1−k2)·0.01, Dy=0.01, D=0.05:
    // K_eff = 2.5e6 + 475e3/0.05 = 12e6; F = 600e3;
    // ζ = 2·475e3·0.04/(π·12e6·0.0025) = 38000/94247.8 ≈ 0.40319.
    let p = DeviceParams {
        kind: DeviceKind::MetallicDamper,
        k1: 50.0e6,
        k2: 2.5e6,
        qd: 475.0e3,
        ..DeviceParams::default()
    };
    let r = device_response(&p, 0.05, 0.0);
    close(r.k_eff, 12.0e6, 1.0);
    close(r.force_at_d, 600.0e3, 1.0);
    close(r.zeta_eff, 0.40319, 1.0e-4);
    close(bilinear_force(&p, 0.05), 600.0e3, 1.0);
}

#[test]
fn fps_response_and_pendulum_period() {
    // W=5e6, R=2, μ=0.05, Dy=0.01, D=0.2:
    // K_eff = W/R + μW/D = 2.5e6 + 250e3/0.2 = 3.75e6; F = 750e3;
    // ζ = 2·250e3·0.19/(π·3.75e6·0.04) ≈ 0.20162.
    let p = DeviceParams {
        kind: DeviceKind::FrictionPendulum,
        ..DeviceParams::default()
    };
    let r = device_response(&p, 0.2, 0.0);
    close(r.k_eff, 3.75e6, 1.0);
    close(r.force_at_d, 750.0e3, 1.0);
    close(r.zeta_eff, 0.20162, 1.0e-4);
    close(bilinear_force(&p, 0.2), 750.0e3, 1.0);
    // Frictionless pendulum period T = 2π·sqrt(R/g) ≈ 2.837 s, via
    // m = W/g on the pendulum stiffness W/R.
    let g = 9.81;
    let t = 2.0 * PI * ((p.weight / g) / (p.weight / p.radius)).sqrt();
    close(t, 2.0 * PI * (p.radius / g).sqrt(), 1.0e-12);
    close(t, 2.837, 1.0e-3);
}

#[test]
fn viscous_damper_force_and_cap() {
    // C=100e3, α=0.3, v=0.5: F = 100e3·0.5^0.3 ≈ 81225.2 N.
    let p = DeviceParams {
        kind: DeviceKind::ViscousDamper,
        c_damp: 100.0e3,
        alpha_exp: 0.3,
        ..DeviceParams::default()
    };
    let r = device_response(&p, 0.2, 0.5);
    close(r.force_at_d, 81_225.2, 1.0);
    close(r.k_eff, 81_225.2 / 0.2, 10.0);
    close(r.energy_per_cycle, PI * 81_225.2 * 0.2, 10.0);
    close(r.zeta_eff, 0.0, 1.0e-12);
    // f_max caps the force; no static backbone.
    let capped = DeviceParams { f_max: 50.0e3, ..p };
    close(device_response(&capped, 0.2, 0.5).force_at_d, 50.0e3, 1.0);
    close(bilinear_force(&p, 0.2), 0.0, 1.0e-12);
    // Zero displacement guards the secant.
    close(device_response(&p, 0.0, 0.5).k_eff, 0.0, 1.0e-12);
}

#[test]
fn spectrum_shape_hand_calc() {
    let c = Coefficients::default();
    // αmax=0.16, Tg=0.45, ζ=0.05 → η2=1, γ=0.9, η1=0.02.
    close(
        spectrum_alpha(0.16, 0.0, 0.45, 0.05, &c),
        0.45 * 0.16,
        1.0e-12,
    );
    close(spectrum_alpha(0.16, 0.2, 0.45, 0.05, &c), 0.16, 1.0e-12); // plateau
    close(spectrum_alpha(0.16, 0.45, 0.45, 0.05, &c), 0.16, 1.0e-12); // at Tg
    // Curved branch T=0.9: (0.5)^0.9·0.16 ≈ 0.08572.
    close(spectrum_alpha(0.16, 0.9, 0.45, 0.05, &c), 0.08572, 1.0e-4);
    // Long-period branch continuous at T=5Tg=2.25: 0.2^0.9·0.16 ≈ 0.03762.
    close(spectrum_alpha(0.16, 2.25, 0.45, 0.05, &c), 0.03762, 1.0e-4);
    // Higher damping lowers the plateau: ζ=0.2 → η2=1−0.15/0.4=0.625.
    close(
        spectrum_alpha(0.16, 0.45, 0.45, 0.2, &c),
        0.625 * 0.16,
        1.0e-12,
    );
    // η2 floor 0.55 at very high damping.
    close(
        spectrum_alpha(0.16, 0.45, 0.45, 0.5, &c),
        0.55 * 0.16,
        1.0e-12,
    );
}

/// System-matched LRB for the isolation check: 20 bearings under
/// W=20e6 N, per bearing k2=4e5, Qd=30e3 (ΣQd = 0.03W), Dy=0.01.
fn matched_device() -> DeviceParams {
    DeviceParams {
        k1: 3.4e6,
        k2: 4.0e5,
        qd: 30.0e3,
        ..DeviceParams::default()
    }
}

#[test]
fn check_isolation_long_period_beta_below_one() {
    // Rare level αmax=0.90, Tg=0.45, T_fixed=0.7.  Hand iteration
    // converges near D≈0.25 m, T_iso≈2.78 s, α_iso≈0.132,
    // α_fixed=(0.45/0.7)^0.9·0.9≈0.605, β≈0.22.
    let input = IsolationInput {
        alpha_max: 0.90,
        period_fixed_s: 0.7,
        ..IsolationInput::default()
    };
    let r = check_isolation(&input, &matched_device(), &Coefficients::default());
    assert!(
        r.period_iso_s > 2.0 && r.period_iso_s < 3.5,
        "T={}",
        r.period_iso_s
    );
    assert!(
        r.disp_demand_m > 0.15 && r.disp_demand_m < 0.4,
        "D={}",
        r.disp_demand_m
    );
    assert!(r.beta < 0.5 && r.beta > 0.0, "beta={}", r.beta);
    close(r.alpha_fixed, 0.6047, 1.0e-3);
    assert_eq!(r.rows.len(), 6);
    // β row, rare displacement 0.35 <= 2.5·0.15=0.375, shear strain
    // 0.35/0.15≈2.333 <= 2.5, pressure (20e6/20)/0.5=2 MPa <= 15,
    // no uplift, ζ_total ≈ 0.19 <= 0.30: all ok.
    for row in &r.rows {
        assert!(row.ok, "{} ratio={}", row.name, row.ratio);
    }
    close(r.rows[3].value, 2.0, 1.0e-9);
    close(r.rows[4].value, 0.0, 1.0e-12);
}

#[test]
fn check_isolation_ng_rows() {
    // Rare displacement 0.5 m > 0.375 m limit and shear strain
    // 0.5/0.15 ≈ 3.33 > 2.5; small area → pressure NG; uplift → tension.
    let input = IsolationInput {
        alpha_max: 0.90,
        period_fixed_s: 0.7,
        rare_disp_m: 0.5,
        bearing_area_m2: 0.05, // (20e6/20)/0.05 = 20 MPa > 15
        uplift_n: 20.0e6,      // 20e6/(20·0.05) = 20 MPa > 1
        ..IsolationInput::default()
    };
    let r = check_isolation(&input, &matched_device(), &Coefficients::default());
    assert!(r.rows[0].ok, "beta row"); // β still fine
    assert!(!r.rows[1].ok, "disp row ratio={}", r.rows[1].ratio);
    assert!(!r.rows[2].ok, "shear row ratio={}", r.rows[2].ratio);
    assert!(!r.rows[3].ok, "pressure row ratio={}", r.rows[3].ratio);
    close(r.rows[3].value, 20.0, 1.0e-9);
    assert!(!r.rows[4].ok, "tensile row ratio={}", r.rows[4].ratio);
    close(r.rows[4].value, 20.0, 1.0e-9);
}

#[test]
fn performance_summary_rows() {
    let c = Coefficients::default();
    // 1/600 <= 1/550 ok; 1/200 > 1/250 NG; 1/60 <= 1/50 ok.
    let rows = performance_summary([1.0 / 600.0, 1.0 / 200.0, 1.0 / 60.0], &c);
    assert_eq!(rows.len(), 3);
    assert!(rows[0].ok);
    assert!(!rows[1].ok);
    close(rows[1].ratio, 250.0 / 200.0, 1.0e-12);
    assert!(rows[2].ok);
}

#[test]
fn bridge_bearing_rows() {
    let c = Coefficients::default();
    let rows = bridge_bearing_check(0.05, 0.18, 0.20, 300.0e3, 900.0e3, 800.0e3, &c);
    assert_eq!(rows.len(), 4);
    assert!(rows[0].ok && rows[1].ok && rows[2].ok);
    assert!(!rows[3].ok); // E2 force 900e3 > 800e3
    close(rows[3].ratio, 1.125, 1.0e-12);
    // Editable E2 displacement factor can flip the E2 displacement row.
    let c2 = Coefficients {
        e2_disp_factor: 1.2,
        ..c
    };
    let rows2 = bridge_bearing_check(0.05, 0.18, 0.20, 0.0, 0.0, 1.0, &c2);
    assert!(!rows2[1].ok);
    close(rows2[1].value, 0.216, 1.0e-12);
}

#[test]
fn provenance_all_partial_and_complete() {
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 20);
    for p in &prov {
        assert_eq!(p.status, VerificationStatus::Partial, "{}", p.key);
        assert!(!p.label.is_empty() && !p.source.is_empty());
    }
    let keys: Vec<&str> = prov.iter().map(|p| p.key).collect();
    for k in [
        "shear_strain_limit",
        "pressure_limit_mpa",
        "tensile_limit_mpa",
        "beta_max",
        "damping_cap",
        "perf_drift_freq",
        "e1_disp_factor",
        "e2_disp_factor",
    ] {
        assert!(keys.contains(&k), "missing {k}");
    }
}
