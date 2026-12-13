use super::*;

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn grade_table_bands_and_eps_k() {
    let q345 = grade("Q345").unwrap();
    assert_eq!(q345.band(16.0).f, 305.0);
    assert_eq!(q345.band(16.1).f, 295.0);
    assert_eq!(q345.band(40.0).fv, 170.0);
    assert_eq!(q345.band(100.0).f, 270.0);
    assert_eq!(q345.band(120.0).f, 270.0); // beyond table: last band
    approx(q345.eps_k(), 0.8253, 1e-4);
    assert_eq!(grade("Q355").unwrap().name, "Q345");
    assert_eq!(grade("Q235").unwrap().band(20.0).f, 205.0);
    assert!(grade("S355").is_none());
}

#[test]
fn phi_curves_match_appendix_d_values() {
    // φ at λ = 50/80/100/120/150, Q235 (Appendix D table values,
    // formula D.0.5; c/d coefficients partial).
    let expect = [
        (50.0, [0.9157, 0.8563, 0.6799, 0.5783]),
        (80.0, [0.7829, 0.6878, 0.5538, 0.4671]),
        (100.0, [0.6377, 0.5550, 0.4626, 0.3937]),
        (120.0, [0.4940, 0.4368, 0.3789, 0.3277]),
        (150.0, [0.3389, 0.3078, 0.2796, 0.2484]),
    ];
    for (lam, row) in expect {
        for (k, curve) in [
            BucklingCurve::A,
            BucklingCurve::B,
            BucklingCurve::C,
            BucklingCurve::D,
        ]
        .iter()
        .enumerate()
        {
            approx(phi(*curve, lam, 235.0), row[k], 5e-4);
        }
    }
    // Continuity at λn = 0.215 and φ → 1 for stocky members.
    approx(phi(BucklingCurve::B, 0.0, 345.0), 1.0, 1e-12);
    let lam_crit = 0.215 * std::f64::consts::PI / (345.0 / E_STEEL).sqrt();
    let a = phi(BucklingCurve::B, lam_crit - 1e-6, 345.0);
    let b = phi(BucklingCurve::B, lam_crit + 1e-6, 345.0);
    approx(a, b, 1e-4);
    // Higher grade → lower φ at same λ.
    assert!(phi(BucklingCurve::B, 100.0, 420.0) < phi(BucklingCurve::B, 100.0, 235.0));
}

#[test]
fn classification_boundaries() {
    let eps = grade("Q345").unwrap().eps_k();
    // H400×200×8×13: flange 7.38, web 46.75 → S1 (limits 9εk=7.43,
    // web S1 at α0=2: 65εk=53.6; at α0=0: 33εk=27.2 → web S3).
    let d = PlateDims {
        h: 400.0,
        b: 200.0,
        tw: 8.0,
        tf: 13.0,
    };
    let c2 = classify(ShapeKind::I, &d, 2.0, eps);
    approx(c2.flange_ratio, 7.3846, 1e-3);
    approx(c2.web_ratio, 46.75, 1e-9);
    assert_eq!(c2.class, SectionClass::S1);
    let c0 = classify(ShapeKind::I, &d, 0.0, eps);
    assert_eq!(c0.class, SectionClass::S4); // uniform compression: web capped at S4 (§7.3 not modelled)
    // Thin flange → S5; box flange limit 40εk at S3.
    let thin = PlateDims { tf: 4.0, ..d };
    assert_eq!(
        classify(ShapeKind::I, &thin, 2.0, eps).class,
        SectionClass::S5
    );
    let bx = PlateDims {
        h: 400.0,
        b: 400.0,
        tw: 10.0,
        tf: 10.0,
    };
    let cb = classify(ShapeKind::Box, &bx, 2.0, eps);
    approx(cb.flange_ratio, 38.0, 1e-9);
    assert_eq!(cb.class, SectionClass::S5); // 38 > 45εk = 37.1
}

fn h400() -> SectionProps {
    // H400×200×8×13, exact plate geometry.
    let (h, b, tw, tf): (f64, f64, f64, f64) = (400.0, 200.0, 8.0, 13.0);
    let a = 2.0 * b * tf + (h - 2.0 * tf) * tw;
    let ix = (b * h.powi(3) - (b - tw) * (h - 2.0 * tf).powi(3)) / 12.0;
    let iy = (2.0 * tf * b.powi(3) + (h - 2.0 * tf) * tw.powi(3)) / 12.0;
    SectionProps {
        kind: ShapeKind::I,
        dims: PlateDims { h, b, tw, tf },
        a,
        a_net: a,
        ix,
        iy,
        wx1: ix / (h / 2.0),
        wx2: ix / (h / 2.0),
        wy: iy / (b / 2.0),
        s_na: b * tf * (h / 2.0 - tf / 2.0) + tw * (h / 2.0 - tf).powi(2) / 2.0,
        j: 0.0,
    }
}

fn params(l0: f64) -> MemberParams {
    MemberParams {
        l0x: l0,
        l0y: l0,
        l1: l0,
        curve_x: BucklingCurve::B,
        curve_y: BucklingCurve::C,
        beta_mx: 0.85,
        beta_tx: 0.85,
        beta_my: 0.85,
        beta_ty: 0.85,
        beta_b: 1.0,
        class_override: None,
        flange_restrained: false,
        member_type: 0,
    }
}

#[test]
fn hand_check_compression_bending_column() {
    // Hand check (independent arithmetic): H400×200×8×13 Q345,
    // l0x = l0y = l1 = 4000 mm, N = −800 kN, Mx = 120 kN·m,
    // βmx = βtx = 0.85, curves b (x) / c (y), f = 305 MPa.
    // A = 8192 mm², Ix = 2.296e8, Iy = 1.735e7, Wx = 1.148e6 mm³,
    // rx = 167.4, ry = 46.0 → λx = 23.9, λy = 86.9,
    // φx = 0.940, φy = 0.439, N′Ex = 26529 kN, φb = 0.857.
    // In-plane σ ≈ 190.6 MPa (ratio 0.625), out-of-plane σ ≈ 326.1
    // (ratio 1.069, NG), axial stability ratio 0.729.
    let sec = h400();
    approx(sec.a, 8192.0, 1e-9);
    approx(sec.rx(), 167.43, 0.01);
    approx(sec.ry(), 46.02, 0.01);
    let fc = Forces {
        n: -800e3,
        mx: 120e6,
        my: 0.0,
        v: 0.0,
    };
    let r = check_member(
        &sec,
        &params(4000.0),
        &fc,
        305.0,
        175.0,
        345.0,
        470.0,
        grade("Q345").unwrap().eps_k(),
        None,
        &Coefficients::default(),
    );
    let get = |k: CheckKind| r.checks.iter().find(|c| c.kind == k).unwrap().clone();
    approx(get(CheckKind::AxialStability).ratio, 0.729, 0.005);
    approx(get(CheckKind::CombinedInPlane).demand, 190.6, 1.0);
    approx(get(CheckKind::CombinedInPlane).ratio, 0.625, 0.005);
    approx(get(CheckKind::CombinedOutPlane).demand, 326.1, 1.5);
    assert!(!get(CheckKind::CombinedOutPlane).ok());
    assert_eq!(r.governing().unwrap().kind, CheckKind::CombinedOutPlane);
}

#[test]
fn hand_check_beam_bending_shear_ltb() {
    // Hand check: I500×200×10×16 Q235, Mx = 300 kN·m, V = 200 kN,
    // l1 = 6000 mm, βb = 1.0, f = 215, fv = 125 MPa.
    // A = 11080, Ix = 4.604e8, Wx = 1.841e6, ry = 43.9, S = 1.048e6.
    // Bending σ = 155.2 (0.722), τ = 45.5 (0.364),
    // λy = 136.6, φb = 0.982 → corrected 0.783, stability ratio 0.968.
    let (h, b, tw, tf): (f64, f64, f64, f64) = (500.0, 200.0, 10.0, 16.0);
    let a = 2.0 * b * tf + (h - 2.0 * tf) * tw;
    let ix = (b * h.powi(3) - (b - tw) * (h - 2.0 * tf).powi(3)) / 12.0;
    let iy = (2.0 * tf * b.powi(3) + (h - 2.0 * tf) * tw.powi(3)) / 12.0;
    let sec = SectionProps {
        kind: ShapeKind::I,
        dims: PlateDims { h, b, tw, tf },
        a,
        a_net: a,
        ix,
        iy,
        wx1: ix / (h / 2.0),
        wx2: ix / (h / 2.0),
        wy: iy / (b / 2.0),
        s_na: b * tf * (h / 2.0 - tf / 2.0) + tw * (h / 2.0 - tf).powi(2) / 2.0,
        j: 0.0,
    };
    let mut par = params(6000.0);
    par.beta_b = 1.0;
    let fc = Forces {
        n: 0.0,
        mx: 300e6,
        my: 0.0,
        v: 200e3,
    };
    let r = check_member(
        &sec,
        &par,
        &fc,
        215.0,
        125.0,
        235.0,
        370.0,
        1.0,
        Some(1.0 / 500.0),
        &Coefficients::default(),
    );
    let get = |k: CheckKind| r.checks.iter().find(|c| c.kind == k).unwrap().clone();
    approx(get(CheckKind::BendingStrength).demand, 155.2, 0.5);
    approx(get(CheckKind::BendingStrength).ratio, 0.722, 0.005);
    approx(get(CheckKind::ShearStrength).demand, 45.5, 0.3);
    approx(get(CheckKind::ShearStrength).ratio, 0.364, 0.005);
    approx(get(CheckKind::BendingStability).ratio, 0.968, 0.01);
    approx(get(CheckKind::Deflection).ratio, 0.8, 1e-9);
    assert_eq!(r.class, SectionClass::S1);
}

#[test]
fn hand_check_tension_net_section() {
    // N = 800 kN, A = 5000, An = 4200 mm², Q235 f = 215, fu = 370:
    // gross 160/215 = 0.744, net 190.5/(0.7·370) = 0.735.
    let mut sec = h400();
    sec.a = 5000.0;
    sec.a_net = 4200.0;
    let fc = Forces {
        n: 800e3,
        ..Default::default()
    };
    let r = check_member(
        &sec,
        &params(3000.0),
        &fc,
        215.0,
        125.0,
        235.0,
        370.0,
        1.0,
        None,
        &Coefficients::default(),
    );
    let get = |k: CheckKind| r.checks.iter().find(|c| c.kind == k).unwrap().clone();
    approx(get(CheckKind::AxialStrength).ratio, 0.744, 0.002);
    approx(get(CheckKind::NetFracture).ratio, 0.735, 0.002);
    // No stability check in tension; slenderness uses tension limit.
    assert!(r.checks.iter().all(|c| c.kind != CheckKind::AxialStability));
    approx(get(CheckKind::Slenderness).capacity, 300.0, 1e-9);
}

#[test]
fn phi_b_correction_and_box_exemption() {
    let c = Coefficients::default();
    approx(phi_b_corrected(0.5, &c), 0.5, 1e-12);
    approx(phi_b_corrected(0.982, &c), 0.783, 0.002);
    approx(phi_b_corrected(10.0, &c), 1.0, 1e-12);
    // Stocky box beam: exempt → φb = 1 via check_member path.
    let sec = SectionProps {
        kind: ShapeKind::Box,
        dims: PlateDims {
            h: 400.0,
            b: 300.0,
            tw: 10.0,
            tf: 12.0,
        },
        a: 12000.0,
        a_net: 12000.0,
        ix: 3.0e8,
        iy: 1.5e8,
        wx1: 1.5e6,
        wx2: 1.5e6,
        wy: 1.0e6,
        s_na: 0.0,
        j: 0.0,
    };
    let fc = Forces {
        mx: 200e6,
        ..Default::default()
    };
    let r = check_member(
        &sec,
        &params(6000.0),
        &fc,
        305.0,
        175.0,
        345.0,
        470.0,
        0.8253,
        None,
        &c,
    );
    let stab = r
        .checks
        .iter()
        .find(|c| c.kind == CheckKind::BendingStability)
        .unwrap();
    approx(stab.detail[0].1, 1.0, 1e-12); // φb
}

#[test]
fn beta_from_end_moments_cases() {
    approx(beta_from_end_moments(100.0, 100.0), 1.0, 1e-12);
    approx(beta_from_end_moments(100.0, 0.0), 0.65, 1e-12);
    approx(beta_from_end_moments(100.0, -100.0), 0.3, 1e-12);
    approx(beta_from_end_moments(0.0, 0.0), 1.0, 1e-12);
}

#[test]
fn default_curves_rules() {
    use BucklingCurve::*;
    assert_eq!(
        default_curves(ShapeKind::Pipe, true, false, 1.0, 10.0, "Q345"),
        (A, A)
    );
    assert_eq!(
        default_curves(ShapeKind::Box, false, false, 1.0, 10.0, "Q235"),
        (C, C)
    );
    assert_eq!(
        default_curves(ShapeKind::Box, false, false, 1.0, 10.0, "Q345"),
        (B, B)
    );
    assert_eq!(
        default_curves(ShapeKind::I, true, false, 0.5, 13.0, "Q345"),
        (A, B)
    );
    assert_eq!(
        default_curves(ShapeKind::I, true, false, 1.0, 13.0, "Q345"),
        (B, C)
    );
    assert_eq!(
        default_curves(ShapeKind::I, false, true, 0.5, 13.0, "Q345"),
        (B, B)
    );
    assert_eq!(
        default_curves(ShapeKind::I, false, false, 0.5, 13.0, "Q345"),
        (B, C)
    );
    assert_eq!(
        default_curves(ShapeKind::I, false, false, 0.5, 45.0, "Q345"),
        (C, D)
    );
}
