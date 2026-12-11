use super::*;

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

fn jtg(rh: f64, h: f64) -> Jtg3362CreepShrinkage {
    Jtg3362CreepShrinkage {
        rh,
        h_mm: h,
        ..Default::default()
    }
}

/// Table C.2.2 is the formula evaluated with fcm = 40 MPa (C40) and
/// RH = 55 / 80 %: 45 of the 48 tabulated φ0 values are reproduced to
/// ≤ 0.005 (rounding); three cells differ by ≤ 0.013 (t0=3/RH55/h300 3.305
/// vs 3.31, t0=7/RH55/h200 2.987 vs 3.00, t0=28/RH80/h300 1.685 vs 1.69).
#[test]
fn jtg_phi0_formula_reproduces_table_c22() {
    let base = Jtg3362CreepShrinkage::default();
    let c = base.coeffs;
    for (r, &t0) in base.phi0_t0_axis.iter().enumerate() {
        for b in 0..2 {
            let rh = if b == 0 { 55.0 } else { 80.0 };
            for (k, &h) in base.phi0_h_axis.iter().enumerate() {
                let f = c.phi_rh(rh, h) * c.beta_fcm(40.0) * c.beta_t0(t0);
                let tab = base.phi0_table[r][b * 4 + k];
                assert!(close(f, tab, 0.013), "t0={t0} rh={rh} h={h}: {f} vs {tab}");
            }
        }
    }
}

#[test]
fn jtg_eps_cs0_formula_reproduces_table_c12() {
    let c = CreepShrinkageCoefficients::default();
    let e55 = c.eps_s(40.0, 5.0) * c.beta_rh(55.0);
    let e80 = c.eps_s(40.0, 5.0) * c.beta_rh(80.0);
    // Formula gives 0.5298e-3; the code table prints 0.529 (truncated).
    assert!(close(e55 * 1e3, 0.529, 0.001), "{e55}");
    assert!(close(e80 * 1e3, 0.310, 0.0005), "{e80}");
}

/// Background Table C-1 (10-year ultimate creep coefficient, C40 basis):
/// staged-table method reproduces all 48 values to ≤ 0.011.
#[test]
#[allow(clippy::approx_constant)] // 3.14 is a tabulated creep value, not π
fn jtg_ten_year_creep_matches_background_table() {
    #[rustfmt::skip]
    let tab: [[f64; 8]; 6] = [
        [3.78, 3.36, 3.14, 2.79, 2.73, 2.52, 2.39, 2.20],
        [3.23, 2.88, 2.68, 2.39, 2.32, 2.15, 2.05, 1.88],
        [2.83, 2.51, 2.35, 2.09, 2.04, 1.89, 1.79, 1.65],
        [2.48, 2.20, 2.06, 1.83, 1.79, 1.65, 1.58, 1.44],
        [2.14, 1.91, 1.78, 1.58, 1.55, 1.43, 1.36, 1.25],
        [1.99, 1.76, 1.65, 1.46, 1.44, 1.32, 1.26, 1.15],
    ];
    let t0s = [3.0, 7.0, 14.0, 28.0, 60.0, 90.0];
    let hs = [100.0, 200.0, 300.0, 600.0];
    let mut worst: f64 = 0.0;
    for (r, &t0) in t0s.iter().enumerate() {
        for b in 0..2 {
            for (k, &h) in hs.iter().enumerate() {
                let m = jtg(if b == 0 { 60.0 } else { 80.0 }, h);
                let phi = m.creep_coefficient(3650.0, t0);
                let d = (phi - tab[r][b * 4 + k]).abs();
                worst = worst.max(d);
                assert!(
                    d <= 0.011,
                    "t0={t0} b={b} h={h}: {phi} vs {}",
                    tab[r][b * 4 + k]
                );
            }
        }
    }
    assert!(worst < 0.011);
}

/// Background Table C-1 (10-year shrinkage from anchoring age t0).  The
/// drafters' ts is not stated; ts = 5 d (inside the code's 3–7 d range)
/// reproduces all 40 values to ≤ 0.009e-3 (ts = 3 d: ≤ 0.017e-3).
#[test]
fn jtg_ten_year_shrinkage_matches_background_table() {
    #[rustfmt::skip]
    let tab: [[f64; 8]; 5] = [
        [0.50, 0.45, 0.38, 0.25, 0.30, 0.26, 0.23, 0.15],
        [0.43, 0.41, 0.36, 0.24, 0.25, 0.24, 0.21, 0.14],
        [0.38, 0.38, 0.34, 0.23, 0.22, 0.22, 0.20, 0.13],
        [0.31, 0.34, 0.32, 0.22, 0.18, 0.20, 0.19, 0.12],
        [0.27, 0.32, 0.30, 0.21, 0.16, 0.19, 0.18, 0.12],
    ];
    let t0s = [3.0, 14.0, 28.0, 60.0, 90.0];
    let hs = [100.0, 200.0, 300.0, 600.0];
    for (r, &t0) in t0s.iter().enumerate() {
        for b in 0..2 {
            for (k, &h) in hs.iter().enumerate() {
                let mut m = jtg(if b == 0 { 60.0 } else { 80.0 }, h);
                m.ts = 5.0;
                let e = m.shrinkage_strain(3650.0, t0) * 1e3;
                let d = (e - tab[r][b * 4 + k]).abs();
                assert!(
                    d <= 0.009,
                    "t0={t0} b={b} h={h}: {e} vs {}",
                    tab[r][b * 4 + k]
                );
            }
        }
    }
}

/// Hand calculation (see the 核实 note): C50, RH 80 %, t = 10 000 d.
#[test]
fn jtg_c50_rh80_hand_calc() {
    let cases = [
        // h, t0, φ, εcs(t,t0)×1e3
        (200.0, 7.0, 2.2149, 0.27379),
        (200.0, 28.0, 1.7052, 0.24928),
        (600.0, 7.0, 1.99454, 0.20067),
        (600.0, 28.0, 1.53413, 0.19240),
    ];
    for (h, t0, phi_ref, eps_ref) in cases {
        let m = jtg(80.0, h);
        let phi = m.creep_coefficient(10000.0, t0);
        let eps = m.shrinkage_strain(10000.0, t0) * 1e3;
        assert!(
            close(phi, phi_ref, 2e-3 * phi_ref),
            "h={h} t0={t0}: φ={phi}"
        );
        assert!(
            close(eps, eps_ref, 2e-3 * eps_ref),
            "h={h} t0={t0}: ε={eps}"
        );
    }
    // βH cap at 1500 for h = 600 mm.
    assert!(close(jtg(80.0, 600.0).beta_h(), 1500.0, 1e-9));
}

#[test]
fn jtg_high_strength_and_rules() {
    let mut m = jtg(80.0, 200.0);
    m.fcu_k = 60.0;
    m.fck = jtg3362_fck(60.0);
    assert!(close(m.fck, 38.5, 1e-12));
    let f = (32.4f64 / 38.5).sqrt();
    assert!(close(m.phi0(28.0), 1.74 * f, 1e-9));
    assert!(close(m.eps_cs0(), 0.310e-3 * f, 1e-12));
    // t0 > 90 rule.
    let m = jtg(80.0, 200.0);
    let c = m.coeffs;
    assert!(close(
        m.phi0(180.0),
        1.39 * c.beta_t0(180.0) / c.beta_t0(90.0),
        1e-12
    ));
    // Interpolation in h and t0.
    let m = jtg(80.0, 250.0);
    assert!(close(
        m.phi0(21.0),
        0.5 * (0.5 * (1.99 + 1.92) + 0.5 * (1.74 + 1.69)),
        1e-12
    ));
    // Fly ash 20 %, t0 = 28 → 0.50.
    let mut m = jtg(80.0, 200.0);
    m.fly_ash_percent = 20.0;
    assert!(close(m.phi0(28.0), 1.74 * 0.50, 1e-12));
    // Formula method C40, RH 80 = table to rounding.
    let m = Jtg3362CreepShrinkage {
        method: JtgMethod::Formula,
        fcu_k: 40.0,
        fck: 26.8,
        ..jtg(80.0, 200.0)
    };
    assert!(close(m.fcm(), 40.0, 1e-12));
    assert!(close(m.phi0(28.0), 1.74, 0.005));
}

/// SOFiSTiK verification DCE-MC2 (CEB-FIP MC1990): C35/45, h = 500 mm,
/// RH 80 %, t0 = 28 d, ts = 0, t = 36 500 d, T = 20 °C, cement N.
#[test]
fn mc90_sofistik_benchmark() {
    let m = CebFip1990CreepShrinkage {
        fck: 35.0,
        rh: 80.0,
        h_mm: 500.0,
        ts: 0.0,
        temperature_c: Some(20.0),
        ..Default::default()
    };
    assert!(close(m.adjusted_loading_age(28.0), 27.947, 1e-3));
    assert!(close(m.coeffs.beta_h(80.0, 500.0), 1359.702, 1e-2));
    let phi0 = m.phi0(28.0);
    assert!(close(phi0, 1.566, 1e-3), "{phi0}");
    // SOFiSTiK applies no temperature factor to βH at exactly 20 °C?  At
    // 20 °C βT = exp(1500/293 − 5.12) = 0.9995, negligible.
    let phi = m.creep_coefficient(36500.0, 28.0);
    assert!(close(phi, 1.5489, 2e-3), "{phi}");
    let eps = m.shrinkage_strain(36500.0, 28.0);
    assert!(close(eps, 25.146e-5, 0.02e-5), "{eps}");
}

#[test]
fn mc90_strength_development() {
    let m = CebFip1990CreepShrinkage::default();
    assert!(close(m.beta_cc(28.0), 1.0, 1e-12));
    assert!(close(m.beta_cc(7.0), (-0.25f64).exp(), 1e-12));
    assert!(close(m.ec_at(7.0), (-0.125f64).exp() * m.ec28(), 1e-9));
    assert!(close(m.ec28(), 21500.0 * 4.3f64.cbrt(), 1e-6));
}

fn product_kernel_fit(m: &Jtg3362CreepShrinkage) -> DirichletSeries {
    DirichletSeries::fit(&|xi| m.beta_c(xi), &DirichletFitOptions::default())
}

#[test]
fn dirichlet_fit_of_beta_c_is_accurate() {
    let m = jtg(80.0, 200.0);
    let s = product_kernel_fit(&m);
    assert!(s.a.iter().all(|a| *a >= 0.0));
    let mut worst: f64 = 0.0;
    for i in 0..=40 {
        let xi = 10f64.powf(i as f64 / 10.0); // 1 .. 1e4 d
        let e = (s.eval(xi) - m.beta_c(xi)).abs();
        worst = worst.max(e);
    }
    // Absolute error on βc ∈ [0,1] below 0.005.
    assert!(worst < 5e-3, "worst {worst}");
}

/// Exponential algorithm vs direct superposition for a stress history.
#[test]
fn exponential_algorithm_matches_superposition() {
    let m = jtg(80.0, 200.0);
    let s = product_kernel_fit(&m);
    let ec28 = 34500.0;
    let times = [7.0, 28.0, 60.0, 365.0, 1000.0];
    let ds = [-10.0, -5.0, 3.0, -2.0, 0.0];
    // Insert output-only steps (zero increment) on a fine grid.
    let mut tt: Vec<f64> = Vec::new();
    let mut dd: Vec<f64> = Vec::new();
    let grid = log_time_grid(7.0, 10000.0, 20, 0.5);
    let mut all: Vec<(f64, f64)> = times.iter().cloned().zip(ds.iter().cloned()).collect();
    for g in grid {
        if !times.iter().any(|t| (t - g).abs() < 1e-9) {
            all.push((g, 0.0));
        }
    }
    all.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    for (t, d) in &all {
        tt.push(*t);
        dd.push(*d);
    }
    let eps = exponential_creep_history(&m, &s, &tt, &dd, ec28);
    let phi = |t: f64, t0: f64| m.creep_coefficient(t, t0);
    let mut worst_rel: f64 = 0.0;
    for (k, &t) in tt.iter().enumerate() {
        let r = superposition_creep_strain(&phi, &tt, &dd, ec28, t);
        if t > 30.0 {
            worst_rel = worst_rel.max((eps[k] - r).abs() / r.abs());
        }
    }
    assert!(worst_rel < 0.01, "worst rel {worst_rel}");
}

#[test]
fn aging_coefficient_relaxation_method() {
    let m = CebFip1990CreepShrinkage::default();
    let ec28 = m.ec28();
    let phi = |t: f64, t0: f64| m.creep_coefficient(t, t0);
    let ec = |t: f64| m.ec_at(t);
    let chi = aging_coefficient(
        &phi,
        &ec,
        ec28,
        28.0,
        10000.0,
        AgingCoefficientMethod::RelaxationFunction {
            steps_per_decade: 20,
        },
    );
    assert!(chi > 0.6 && chi < 0.95, "χ = {chi}");
    // Refinement converges.
    let chi2 = aging_coefficient(
        &phi,
        &ec,
        ec28,
        28.0,
        10000.0,
        AgingCoefficientMethod::RelaxationFunction {
            steps_per_decade: 40,
        },
    );
    assert!((chi - chi2).abs() < 5e-3, "{chi} vs {chi2}");
    // Relaxation function satisfies the Volterra equation at the end.
    let j = |a: f64, b: f64| compliance(phi(a, b), ec(b), ec28);
    let (g, r) = relaxation_function(&j, 28.0, 10000.0, 40);
    let mut dsig = vec![r[0]];
    for k in 1..r.len() {
        dsig.push(r[k] - r[k - 1]);
    }
    // Step-wise superposition of ΔR at grid points ≈ 1 (unit strain).
    let e = superposition_total_strain(&j, &g, &dsig, 10000.0);
    assert!((e - 1.0).abs() < 0.02, "{e}");
    // AAEM: ε = σ0 J + (R − E0)/E_aaem = 1.
    let e0 = ec(28.0);
    let ph = phi(10000.0, 28.0);
    let eaa = age_adjusted_effective_modulus(ph, chi2, e0, ec28);
    let rt = *r.last().unwrap();
    let eps = e0 * j(10000.0, 28.0) + (rt - e0) / eaa;
    assert!((eps - 1.0).abs() < 0.01, "{eps}");
    assert_eq!(
        aging_coefficient(
            &phi,
            &ec,
            ec28,
            28.0,
            1e4,
            AgingCoefficientMethod::default()
        ),
        0.8
    );
}

#[test]
fn provenance_tables_cover_defaults() {
    let p = Jtg3362CreepShrinkage::provenance();
    assert!(
        p.iter()
            .any(|i| i.key == "beta_h_max" && i.default == 1500.0)
    );
    assert!(CebFip1990CreepShrinkage::provenance().len() >= 8);
}
