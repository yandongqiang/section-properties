use super::*;

fn mat_c30() -> Materials {
    Materials {
        fcu_k: 30.0,
        fc: 14.3,
        ft: 1.43,
        ftk: 2.01,
        ec: 30000.0,
        fy: 360.0,
        fy_c: 360.0,
        fyv: 270.0,
        es: 200000.0,
        plain_bar: false,
    }
}

fn par(as_bot: f64, as_top: f64) -> MemberParams {
    MemberParams {
        as_bot,
        as_top,
        av_s: 0.67,
        ast1_s: 0.335,
        astl: 0.0,
        cover: 25.0,
        a_s: 40.0,
        a_s_top: 40.0,
        bar_dia: 25.0,
        l0x: 3600.0,
        l0y: 3600.0,
        length: 6000.0,
        concentrated_shear: false,
        design_mode: false,
        symmetric: true,
    }
}

fn close(a: f64, b: f64, rel: f64) {
    assert!((a - b).abs() <= rel * b.abs().max(1.0), "{a} vs {b}");
}

#[test]
fn material_tables_and_block_factors() {
    let grades = concrete_grades();
    assert_eq!(grades.len(), 14);
    assert_eq!(grades[0].name, "C15");
    assert_eq!(grades[13].name, "C80");
    let c30 = concrete_grade("C30").unwrap();
    close(c30.fc, 14.3, 1e-9);
    close(c30.ft, 1.43, 1e-9);
    close(c30.ec, 30000.0, 1e-9);
    let c80 = concrete_grade("c80").unwrap();
    close(c80.fc, 35.9, 1e-9);
    for (name, fy) in [("HPB300", 270.0), ("HRB400", 360.0), ("HRB500", 435.0)] {
        close(rebar_grade(name).unwrap().fy, fy, 1e-9);
    }
    // α1/β1/βc boundaries (§6.2.6/§6.3.1).
    close(alpha1(50.0), 1.0, 1e-12);
    close(alpha1(65.0), 0.97, 1e-12);
    close(alpha1(80.0), 0.94, 1e-12);
    close(beta1(50.0), 0.80, 1e-12);
    close(beta1(65.0), 0.77, 1e-12);
    close(beta1(80.0), 0.74, 1e-12);
    close(beta_c(65.0), 0.9, 1e-12);
    // ξb: HRB400/C30 = 0.518, HRB500 lower, HPB300 higher.
    let c = Coefficients::default();
    close(xi_b(30.0, 360.0, 200000.0, &c), 0.5176, 1e-3);
    assert!(xi_b(30.0, 435.0, 200000.0, &c) < xi_b(30.0, 360.0, 200000.0, &c));
    assert!(xi_b(30.0, 270.0, 210000.0, &c) > xi_b(30.0, 360.0, 200000.0, &c));
    // φ table nodes and interpolation.
    close(phi_stability(28.0), 1.0, 1e-12);
    close(phi_stability(69.0), 0.75, 1e-12);
    close(phi_stability(31.177), 0.9909, 1e-3);
    close(phi_stability(500.0), 0.19, 1e-12);
    // ea (§6.2.5).
    close(ea(400.0, &c), 20.0, 1e-12);
    close(ea(900.0, &c), 30.0, 1e-12);
}

/// Hand check 1 (flexure): 300×500, C30/HRB400, As = 1658 mm²,
/// h0 = 460: x = 139.1 mm, Mu = 233.0 kN·m (independent arithmetic;
/// also the published GB 50010 worked example found in research).
#[test]
fn hand_flexure() {
    let sec = Section::rect(300.0, 500.0);
    let f = Forces {
        n: 0.0,
        m: 185e6,
        v: 0.0,
        t: 0.0,
    };
    let r = check_member(
        &sec,
        &mat_c30(),
        &par(1658.0, 0.0),
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    let chk = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::Flexure)
        .unwrap();
    close(chk.capacity / 1e6, 233.04, 2e-3);
    close(chk.ratio, 0.7938, 2e-3);
    let x = chk.detail.iter().find(|(s, _)| *s == "x(mm)").unwrap().1;
    close(x, 139.13, 2e-3);
    // Negative moment uses the top steel.
    let f2 = Forces { m: -185e6, ..f };
    let r2 = check_member(
        &sec,
        &mat_c30(),
        &par(0.0, 1658.0),
        &f2,
        None,
        None,
        &Coefficients::default(),
    );
    close(
        r2.checks
            .iter()
            .find(|k| k.kind == CheckKind::Flexure)
            .unwrap()
            .ratio,
        chk.ratio,
        1e-9,
    );
    // Design mode: required As for M = 185 kN·m is 1263 mm² by the
    // αs closed form.
    let mut p = par(0.0, 0.0);
    p.design_mode = true;
    p.symmetric = false;
    let r3 = check_member(
        &sec,
        &mat_c30(),
        &p,
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    close(r3.required.as_bot, 1262.5, 5e-3);
}

/// Hand check 2 (eccentric compression): 400×400, C40/HRB400,
/// As = As' = 1256 mm², N = 1200 kN, M = 180 kN·m, ea = 20 mm:
/// x = 157.1 mm, capacity about As = 482.5 kN·m, demand 396.0,
/// ratio 0.821.  Axial φ at l0 = 3.6 m: 0.991, cap 3532 kN.
#[test]
fn hand_eccentric_compression() {
    let sec = Section::rect(400.0, 400.0);
    let mat = Materials {
        fcu_k: 40.0,
        fc: 19.1,
        ft: 1.71,
        ftk: 2.39,
        ec: 32500.0,
        ..mat_c30()
    };
    let f = Forces {
        n: -1200e3,
        m: 180e6,
        v: 0.0,
        t: 0.0,
    };
    let r = check_member(
        &sec,
        &mat,
        &par(1256.0, 1256.0),
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    let ecc = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::EccentricCompression)
        .unwrap();
    close(ecc.capacity / 1e6, 482.45, 3e-3);
    close(ecc.demand / 1e6, 396.0, 1e-9);
    close(ecc.ratio, 0.8208, 3e-3);
    let ax = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::AxialCompression)
        .unwrap();
    close(ax.capacity / 1e3, 3531.9, 3e-3);
    // Small eccentricity: N = 3000 kN, M = 60 kN·m still solves and
    // ξ exceeds ξb.
    let f2 = Forces {
        n: -3000e3,
        m: 60e6,
        ..f
    };
    let r2 = check_member(
        &sec,
        &mat,
        &par(1256.0, 1256.0),
        &f2,
        None,
        None,
        &Coefficients::default(),
    );
    let ecc2 = r2
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::EccentricCompression)
        .unwrap();
    let xi = ecc2.detail.iter().find(|(s, _)| *s == "ξ").unwrap().1;
    assert!(xi > 0.518, "ξ = {xi}");
    assert!(ecc2.ratio > 0.0 && ecc2.ratio.is_finite());
    // Cm·ηns magnification: equal end moments, single curvature.
    let (m, cm, eta, exempt) = magnified_moment(
        180e6,
        180e6,
        1200e3,
        3600.0,
        115.47,
        400.0,
        360.0,
        160000.0,
        &mat,
        &Coefficients::default(),
    );
    assert!(!exempt);
    close(cm, 1.0, 1e-9);
    assert!(eta > 1.0 && m > 180e6);
    // §6.2.3 exemption: short member, double curvature.
    let (_, _, _, exempt2) = magnified_moment(
        -90e6,
        180e6,
        600e3,
        2400.0,
        115.47,
        400.0,
        360.0,
        160000.0,
        &mat,
        &Coefficients::default(),
    );
    assert!(exempt2);
}

/// Hand check 3 (shear + crack + stiffness): 300×600, C30/HRB400,
/// As = 1963 mm², h0 = 560, stirrups 2-leg ⌀8@150 HPB300:
/// Vcs = 269.6 kN, section limit 600.6 kN; Mq = 150 kN·m gives
/// σs = 156.8 MPa, ψ = 0.718, wmax = 0.149 mm, Bs = 82 455 kN·m².
#[test]
fn hand_shear_crack_stiffness() {
    let sec = Section::rect(300.0, 600.0);
    let mut p = par(1963.0, 402.0);
    p.av_s = 2.0 * 50.3 / 150.0;
    let f = Forces {
        n: 0.0,
        m: 260e6,
        v: 200e3,
        t: 0.0,
    };
    let svc = ServiceForces {
        nq: 0.0,
        mq: 150e6,
        mk: 0.0,
        defl_ratio_elastic: Some(1.0 / 600.0),
    };
    let r = check_member(
        &sec,
        &mat_c30(),
        &p,
        &f,
        None,
        Some(&svc),
        &Coefficients::default(),
    );
    let shear = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::Shear)
        .unwrap();
    close(shear.capacity / 1e3, 269.57, 3e-3);
    let slim = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::ShearSection)
        .unwrap();
    close(slim.capacity / 1e3, 600.6, 2e-3);
    let crack = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::CrackWidth)
        .unwrap();
    close(crack.demand, 0.1489, 5e-3);
    let defl = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::Deflection)
        .unwrap();
    let bs = defl
        .detail
        .iter()
        .find(|(s, _)| *s == "Bs(kN·m2)")
        .unwrap()
        .1;
    close(bs, 82454.6, 5e-3);
    // Design mode shear: V = 320 kN needs Av/s = (320−168.2)/(270·560).
    let mut pd = p;
    pd.design_mode = true;
    let fd = Forces { v: 320e3, ..f };
    let rd = check_member(
        &sec,
        &mat_c30(),
        &pd,
        &fd,
        None,
        None,
        &Coefficients::default(),
    );
    let v_conc: f64 = 0.7 * 1.43 * 300.0 * 560.0;
    close(
        rd.required.av_s,
        ((320e3 - v_conc) / (270.0 * 560.0)).max(0.24 * 1.43 / 270.0 * 300.0),
        3e-3,
    );
}

#[test]
fn t_section_and_tension_and_torsion() {
    // T-section first type (x in flange) and second type.
    let sec = Section {
        kind: ShapeKind::Tee,
        b: 300.0,
        h: 600.0,
        bf_top: 1200.0,
        hf_top: 100.0,
        bf_bot: 300.0,
        hf_bot: 0.0,
    };
    let f = Forces {
        n: 0.0,
        m: 400e6,
        v: 0.0,
        t: 0.0,
    };
    let r = check_member(
        &sec,
        &mat_c30(),
        &par(2945.0, 0.0),
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    let chk = r
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::Flexure)
        .unwrap();
    close(chk.capacity / 1e6, 560.96, 3e-3);
    let r2 = check_member(
        &sec,
        &mat_c30(),
        &par(6000.0, 0.0),
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    close(
        r2.checks
            .iter()
            .find(|k| k.kind == CheckKind::Flexure)
            .unwrap()
            .capacity
            / 1e6,
        1056.42,
        3e-3,
    );
    // Axial tension §6.2.22.
    let ft = Forces {
        n: 500e3,
        m: 0.0,
        v: 0.0,
        t: 0.0,
    };
    let rt = check_member(
        &Section::rect(300.0, 500.0),
        &mat_c30(),
        &par(1000.0, 1000.0),
        &ft,
        None,
        None,
        &Coefficients::default(),
    );
    close(
        rt.checks
            .iter()
            .find(|k| k.kind == CheckKind::AxialTension)
            .unwrap()
            .capacity,
        720e3,
        1e-9,
    );
    // Large eccentric tension solves through the unified equilibrium.
    let fe = Forces {
        n: 300e3,
        m: 120e6,
        v: 0.0,
        t: 0.0,
    };
    let re = check_member(
        &Section::rect(300.0, 500.0),
        &mat_c30(),
        &par(1500.0, 500.0),
        &fe,
        None,
        None,
        &Coefficients::default(),
    );
    let et = re
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::EccentricTension)
        .unwrap();
    assert!(et.ratio > 0.0 && et.ratio.is_finite());
    // Pure torsion capacity increases with stirrups.
    let fto = Forces {
        n: 0.0,
        m: 0.0,
        v: 0.0,
        t: 20e6,
    };
    let rto = check_member(
        &Section::rect(300.0, 600.0),
        &mat_c30(),
        &par(1500.0, 1500.0),
        &fto,
        None,
        None,
        &Coefficients::default(),
    );
    let tor = rto
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::Torsion)
        .unwrap();
    // Wt = 300²(1800−300)/6 = 22.5e6; concrete term 0.35·1.43·Wt.
    let wt = 22.5e6;
    assert!(tor.capacity > 0.35 * 1.43 * wt);
}

#[test]
fn circular_and_detailing() {
    let sec = Section {
        kind: ShapeKind::Circular,
        b: 600.0,
        h: 600.0,
        bf_top: 600.0,
        hf_top: 0.0,
        bf_bot: 600.0,
        hf_bot: 0.0,
    };
    let f = Forces {
        n: -2000e3,
        m: 150e6,
        v: 100e3,
        t: 0.0,
    };
    let r = check_member(
        &sec,
        &mat_c30(),
        &par(1500.0, 1500.0),
        &f,
        None,
        None,
        &Coefficients::default(),
    );
    for kind in [
        CheckKind::EccentricCompression,
        CheckKind::AxialCompression,
        CheckKind::Shear,
        CheckKind::MinReinforcement,
        CheckKind::Detailing,
    ] {
        let chk = r.checks.iter().find(|k| k.kind == kind).unwrap();
        assert!(chk.ratio.is_finite() && chk.ratio > 0.0, "{kind:?}");
    }
    // Minimum reinforcement governs a nearly unreinforced beam.
    let r2 = check_member(
        &Section::rect(300.0, 500.0),
        &mat_c30(),
        &par(100.0, 100.0),
        &Forces {
            n: 0.0,
            m: 10e6,
            v: 0.0,
            t: 0.0,
        },
        None,
        None,
        &Coefficients::default(),
    );
    let minr = r2
        .checks
        .iter()
        .find(|k| k.kind == CheckKind::MinReinforcement)
        .unwrap();
    // ρmin = max(0.2%, 0.45·1.43/360) = 0.2% → 300 mm² > 100 mm².
    close(minr.ratio, 3.0, 1e-9);
    // Provenance covers every coefficient field exactly once.
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 44);
    let mut keys: Vec<_> = prov.iter().map(|p| p.key).collect();
    keys.sort();
    keys.dedup();
    assert_eq!(keys.len(), prov.len());
}

#[test]
fn biaxial_contour_hand_check() {
    // 400×400 C30, As = As' = As,side = 1520 mm², Nc = 1500 kN.
    // Hand equilibrium: x ≈ 225 mm, Mux ≈ Muy ≈ 254 kN·m about the
    // centroid; ea = 20 mm adds Nc·ea = 30 kN·m per axis.
    let sec = Section::rect(400.0, 400.0);
    let mat = mat_c30();
    let p = par(1520.0, 1520.0);
    let coef = Coefficients::default();
    let chk = biaxial_check(&sec, &mat, &p, 1500e3, 180e6, 120e6, 1520.0, &coef).unwrap();
    assert_eq!(chk.kind, CheckKind::BiaxialCompression);
    let get = |k: &str| chk.detail.iter().find(|(n, _)| *n == k).unwrap().1;
    close(get("Mux(kN·m)"), 254.0, 0.03);
    close(get("Muy(kN·m)"), get("Mux(kN·m)"), 1e-9);
    close(get("Mx/Mux"), 210.0 / get("Mux(kN·m)"), 1e-9);
    close(get("My/Muy"), 150.0 / get("Muy(kN·m)"), 1e-9);
    // Contour: ratio = rx^α + ry^α with α = 1.5 default.
    let (rx, ry) = (get("Mx/Mux"), get("My/Muy"));
    close(chk.ratio, rx.powf(1.5) + ry.powf(1.5), 1e-12);
    assert!(chk.ratio > 1.0, "expected NG, ratio {}", chk.ratio);
    // Square section: swapping Mx/My keeps the ratio.
    let swapped = biaxial_check(&sec, &mat, &p, 1500e3, 120e6, 180e6, 1520.0, &coef).unwrap();
    close(swapped.ratio, chk.ratio, 1e-12);
    // Editable α: α = 1 is linear, α = 2 quadratic.
    let c1 = Coefficients {
        biaxial_alpha: 1.0,
        ..coef
    };
    close(
        biaxial_check(&sec, &mat, &p, 1500e3, 180e6, 120e6, 1520.0, &c1)
            .unwrap()
            .ratio,
        rx + ry,
        1e-12,
    );
    let c2 = Coefficients {
        biaxial_alpha: 2.0,
        ..coef
    };
    close(
        biaxial_check(&sec, &mat, &p, 1500e3, 180e6, 120e6, 1520.0, &c2)
            .unwrap()
            .ratio,
        rx * rx + ry * ry,
        1e-12,
    );
    // Tension: no biaxial compression check.
    assert!(biaxial_check(&sec, &mat, &p, -100e3, 180e6, 120e6, 1520.0, &coef).is_none());
}
