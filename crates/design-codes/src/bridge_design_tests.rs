use super::*;

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn sn_curve_hand_check() {
    let c = Coefficients::default();
    // At N_C allowable = category.
    approx(sn_allowable(90.0, 2.0e6, &c), 90.0, 1e-9);
    // Knee: 90*(2/5)^(1/3) = 66.31.
    approx(
        sn_allowable(90.0, 5.0e6, &c),
        90.0 * (0.4f64).powf(1.0 / 3.0),
        1e-9,
    );
    // Inverse: N at category = N_C; at knee range = N_D.
    approx(sn_cycles(90.0, 90.0, &c), 2.0e6, 1.0);
    let knee = sn_allowable(90.0, 5.0e6, &c);
    approx(sn_cycles(90.0, knee, &c), 5.0e6, 10.0);
    // Below cut-off: infinite life. Cut-off range = knee*(5e6/1e8)^(1/5).
    let cutoff = knee * (0.05f64).powf(0.2);
    assert!(sn_cycles(90.0, cutoff * 0.99, &c).is_infinite());
    assert!(sn_cycles(90.0, cutoff * 1.01, &c).is_finite());
}

#[test]
fn miner_damage_hand_check() {
    let c = Coefficients::default();
    // 1e6 cycles at category 90 (N=2e6) → D=0.5; plus 5e6 at knee (N=5e6) → 1.0.
    let knee = 90.0 * (0.4f64).powf(1.0 / 3.0);
    let d = fatigue_damage(
        90.0,
        &[
            FatigueBin {
                delta_sigma: 90.0,
                cycles: 1.0e6,
            },
            FatigueBin {
                delta_sigma: knee,
                cycles: 5.0e6,
            },
            FatigueBin {
                delta_sigma: 5.0,
                cycles: 1.0e9,
            }, // below cut-off
        ],
        100.0,
        &c,
    );
    approx(d.damage, 1.5, 1e-9);
    approx(d.ratio, 1.5, 1e-9);
    approx(d.life_years, 100.0 / 1.5, 1e-9);
    assert_eq!(d.governing_bin, 1);
    // Equivalent range: D=1.5 at N_C → range above category.
    assert!(d.equivalent_range > 90.0);
    approx(sn_cycles(90.0, d.equivalent_range, &c), 2.0e6 / 1.5, 100.0);
}

#[test]
fn rainflow_lite_counts() {
    // Simple repeated cycle 0→10→0→10→0: ranges of 10.
    let bins = rainflow_bins(&[0.0, 10.0, 0.0, 10.0, 0.0], 1.0);
    let total: f64 = bins.iter().map(|b| b.cycles).sum();
    assert!(total >= 1.5 && total <= 2.5, "bins {bins:?}");
    assert!(bins.iter().all(|b| (b.delta_sigma - 10.0).abs() < 1e-9));
    // Nested small cycle inside big excursion.
    let bins2 = rainflow_bins(&[0.0, 100.0, 40.0, 60.0, 0.0], 10.0);
    assert!(
        bins2
            .iter()
            .any(|b| (b.delta_sigma - 20.0).abs() < 1e-9 && b.cycles >= 10.0)
    );
}

#[test]
fn stiffener_hand_check() {
    let c = Coefficients::default();
    approx(k_tau(0.0, 1400.0), 5.34, 1e-12);
    approx(k_tau(1400.0, 1400.0), 9.34, 1e-9);
    approx(k_tau(700.0, 1400.0), 4.0 + 5.34 * 4.0, 1e-9);
    let i = StiffenerInput {
        web_height: 1400.0,
        web_thickness: 14.0,
        spacing: 1400.0,
        stiff_width: 120.0,
        stiff_thickness: 12.0,
        double_sided: false,
        long_spacing: 0.0,
        flange_outstand: 293.0,
        flange_thickness: 28.0,
        fy: 345.0,
        es: 206_000.0,
        shear_force: 1.0e6,
        patch_force: 0.0,
        bearing_length: 0.0,
    };
    let r = stiffener_check(&i, &c);
    approx(r.web_slenderness, 100.0, 1e-9);
    assert!(r.stiffeners_required);
    approx(r.spacing_limit, 2000.0, 1e-9); // min(2*1400, 2000)
    // Inertia provided 120^3*12/3; required 1.5*1400*14^3*1.
    approx(r.inertia_provided, 120f64.powi(3) * 12.0 / 3.0, 1.0);
    approx(r.inertia_required, 1.5 * 1400.0 * 14f64.powi(3), 1.0);
    // τ_cr = 9.34*0.904*206000*(14/1400)^2 = 173.9 < fy/√3=199.2.
    approx(r.tau_cr, 9.34 * 0.904 * 206_000.0 * 0.0001, 0.5);
    approx(r.tau_demand, 1.0e6 / (1400.0 * 14.0), 1e-9);
    assert!(r.shear_ratio < 1.0);
    // No stiffeners on slender web → NG.
    let mut i2 = i;
    i2.spacing = 0.0;
    assert!(stiffener_check(&i2, &c).ratio.is_infinite());
    // Patch loading capacity formula.
    let mut i3 = i;
    i3.patch_force = 500_000.0;
    i3.bearing_length = 200.0;
    let r3 = stiffener_check(&i3, &c);
    approx(
        r3.patch_capacity,
        0.5 * 196.0 * (206_000.0f64 * 345.0).sqrt() * (1.0 + 200.0 / 1400.0),
        10.0,
    );
}

#[test]
fn crack_width_hand_check() {
    let c = Coefficients::default();
    // w = 1.0*1.5*1.0*200/200000*(30+16)/(0.36+1.7*0.02)
    let w = crack_width(
        &CrackInput {
            sigma_ss: 200.0,
            es: 200_000.0,
            cover: 30.0,
            bar_dia: 16.0,
            rho_te: 0.02,
            ml_over_ms: 1.0,
            plain: false,
            tension_member: false,
        },
        &c,
    );
    approx(w, 1.5 * 0.001 * 46.0 / (0.36 + 0.034), 1e-12);
}

#[test]
fn deck_crack_closes_demo_tension() {
    let c = Coefficients::default();
    // Composite demo deck tensile stress ~2.72 MPa ratio → σ_ct≈4.49 MPa.
    let r = deck_crack_check(4.49, 250.0, 2500.0, 30.0, 16.0, 200_000.0, false, &c);
    // A_te = 0.5*250*1000=125000; T=561250 N/m; σ_s=224.5 MPa.
    approx(r.sigma_ss, 4.49 * 125_000.0 / 2500.0, 1e-9);
    assert!(
        r.required_as_per_m > 2500.0,
        "required {}",
        r.required_as_per_m
    );
    // Providing required As passes both limits.
    let r2 = deck_crack_check(
        4.49,
        250.0,
        r.required_as_per_m,
        30.0,
        16.0,
        200_000.0,
        false,
        &c,
    );
    assert!(r2.ratio <= 1.0 + 1e-9, "ratio {}", r2.ratio);
    assert!(r2.sigma_ss <= c.deck_sigma_s_limit + 1e-6);
    // No tension → no requirement.
    let r3 = deck_crack_check(-1.0, 250.0, 2500.0, 30.0, 16.0, 200_000.0, false, &c);
    approx(r3.required_as_per_m, 0.0, 1e-12);
    approx(r3.crack_width, 0.0, 1e-12);
}

#[test]
fn bearing_and_movement_hand_check() {
    let c = Coefficients::default();
    let b = bearing_check(BearingKind::Pot, 3000.0, 0.0, &c);
    approx(b.required_area, 3000.0 * 1000.0 / 30.0, 1e-9);
    assert_eq!(b.recommended, BearingKind::Pot);
    assert_eq!(recommend_bearing(1500.0), BearingKind::LaminatedRubber);
    assert_eq!(recommend_bearing(20000.0), BearingKind::Spherical);
    let m = movement(
        &MovementInput {
            length: 30_000.0,
            delta_t_rise: 25.0,
            delta_t_fall: 25.0,
            include_shrinkage_creep: true,
        },
        &c,
    );
    approx(m.closing, 1e-5 * 25.0 * 30_000.0, 1e-9); // 7.5 mm
    approx(m.opening, 7.5 + 5e-4 * 30_000.0, 1e-9); // 22.5 mm
    approx(m.required_gap, 47.5, 1e-9);
}

#[test]
fn provenance_covers_all_fields() {
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 42);
    assert!(prov.iter().all(|p| p.status == VerificationStatus::Partial));
}
