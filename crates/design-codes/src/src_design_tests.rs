use super::*;

fn sec() -> Section {
    // 600×600 concrete, H400×300×12×20 shape (cover 100 top/bottom).
    Section {
        b: 600.0,
        h: 600.0,
        shape_h: 400.0,
        shape_b: 300.0,
        shape_tw: 12.0,
        shape_tf: 20.0,
        shape_offset: 0.0,
    }
}

fn mat() -> Materials {
    // C40 / HRB400 / Q355 (fa = 295 MPa for tf = 20 mm band).
    Materials {
        fcu_k: 40.0,
        fc: 19.1,
        ft: 1.71,
        ftk: 2.39,
        ec: 32_500.0,
        fy: 360.0,
        fy_c: 360.0,
        fyv: 270.0,
        es: 200_000.0,
        fa: 295.0,
        ea_mod: 206_000.0,
    }
}

fn par() -> MemberParams {
    MemberParams {
        as_bot: 1963.0,
        as_top: 1963.0,
        av_s: 2.094, // 4 legs Φ10 @ 150
        cover: 25.0,
        a_s: 45.0,
        a_s_top: 45.0,
        l0x: 3600.0,
        l0y: 3600.0,
        length: 3600.0,
        seismic_grade: 2,
        design_mode: false,
        symmetric: true,
    }
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn pure_compression_and_tension_hand_check() {
    let (s, m, p) = (sec(), mat(), par());
    // Aa = 2·300·20 + 360·12 = 16320 mm².
    close(s.shape_area(), 16_320.0, 1e-9);
    close(s.shape_cover(), 100.0, 1e-9);
    // N0 = 19.1·(360000−16320) + 360·3926 + 295·16320.
    let n0 = 19.1 * 343_680.0 + 360.0 * 3926.0 + 295.0 * 16_320.0;
    close(pure_compression(&s, &m, &p), n0, 1.0);
    close(n0, 12_792_048.0, 1.0);
    // Nt = 360·3926 + 295·16320.
    close(pure_tension(&s, &m, &p), 6_227_760.0, 1.0);
    // Interaction curve endpoints.
    let coef = Coefficients::default();
    let curve = interaction_curve(&s, &m, &p, &coef, 25);
    close(curve.first().unwrap().nc, -6_227_760.0, 1.0);
    close(curve.last().unwrap().nc, n0, 1.0);
    // Monotone nc along the curve, positive moments inside.
    for w in curve.windows(2) {
        assert!(w[1].nc >= w[0].nc - 1.0, "{w:?}");
    }
    assert!(curve.iter().all(|q| q.mu >= -1.0));
}

#[test]
fn flexure_capacity_between_plastic_bounds() {
    let (s, m, p) = (sec(), mat(), par());
    let coef = Coefficients::default();
    let mu = moment_capacity(&s, &m, &p, &coef, 0.0, false).unwrap();
    // Plastic estimate about the centroid: shape flanges
    // 2 × 1.77 MN × 190 mm = 673 kN·m, web 12·360²/4·295
    // = 115 kN·m, rebar couple 707 kN × 510 mm = 360 kN·m, plus
    // the concrete block (NA above centroid) ≈ 130 kN·m, so the
    // fibre result must sit near the ≈1278 kN·m sum.
    assert!(mu > 1150e6 && mu < 1450e6, "Mu = {} kN·m", mu / 1e6);
    // Hogging equals sagging for the symmetric section.
    let mu_h = moment_capacity(&s, &m, &p, &coef, 0.0, true).unwrap();
    close(mu, mu_h, 1e3);
    // Outside the curve.
    assert!(moment_capacity(&s, &m, &p, &coef, 20e6, false).is_none());
    assert!(moment_capacity(&s, &m, &p, &coef, -7e6, false).is_none());
}

#[test]
fn balanced_point_hand_check() {
    let (s, m, p) = (sec(), mat(), par());
    let coef = Coefficients::default();
    // c_b = εcu·h0/(εcu + fy/Es) = 0.0033·555/(0.0033+0.0018).
    let cb = balanced_c(&s, &m, &p, &coef);
    close(cb, 0.0033 * 555.0 / 0.0051, 0.01);
    let (nc, mu) = nm_at_c(&s, &m, &p, &coef, p.as_bot, p.as_top, false, cb);
    // Concrete block alone ≈ 3.14 MN; shape/rebar add compression.
    assert!(nc > 2.5e6 && nc < 5.0e6, "Nc,bal = {} kN", nc / 1e3);
    let mu0 = moment_capacity(&s, &m, &p, &coef, 0.0, false).unwrap();
    assert!(
        mu > mu0,
        "balanced Mu {mu} should exceed pure-flexure {mu0}"
    );
    // Capacity at the balanced axial force reproduces mu.
    let mu_at = moment_capacity(&s, &m, &p, &coef, nc, false).unwrap();
    close(mu_at, mu, mu * 1e-6);
}

#[test]
fn shear_superposition_hand_check() {
    let (s, m, p) = (sec(), mat(), par());
    let coef = Coefficients::default();
    // V = 500 kN, M = 750 kN·m, h0 = 555: λ = 750e6/(500e3·555).
    let (vc, vs, vw, vn, lambda) = shear_parts(&s, &m, &p, &coef, 0.0, 750e6, 500e3);
    let lam = 750e6 / (500e3 * 555.0);
    close(lambda, lam, 1e-12);
    close(vc, (1.75 / (lam + 1.0)) * 1.71 * 600.0 * 555.0, 1.0);
    close(vs, 270.0 * 2.094 * 555.0, 1.0);
    close(vw, 0.58 * 295.0 * 12.0 * 360.0, 1.0);
    close(vn, 0.0, 1e-12);
    // Axial compression adds 0.07·min(N, 0.3·fc·A).
    let (_, _, _, vn2, _) = shear_parts(&s, &m, &p, &coef, 1.5e6, 750e6, 500e3);
    close(vn2, 0.07 * 1.5e6, 1.0);
    let (_, _, _, vn3, _) = shear_parts(&s, &m, &p, &coef, 40e6, 750e6, 500e3);
    close(vn3, 0.07 * 0.3 * 19.1 * 360_000.0, 1.0);
    // Section limit: 0.25·1.0·19.1·600·555 + 0.58·295·12·360.
    close(
        shear_section_limit(&s, &m, &p, &coef),
        0.25 * 19.1 * 600.0 * 555.0 + 0.58 * 295.0 * 12.0 * 360.0,
        1.0,
    );
}

#[test]
fn axial_ratio_and_member_check() {
    let (s, m, p) = (sec(), mat(), par());
    let coef = Coefficients::default();
    // μN at Nc = 6 MN: 6e6/(19.1·360000 + 295·16320).
    close(
        axial_ratio(&s, &m, &coef, 6e6),
        6e6 / (19.1 * 360_000.0 + 295.0 * 16_320.0),
        1e-12,
    );
    close(coef.axial_ratio_limit(1), 0.70, 0.0);
    close(coef.axial_ratio_limit(2), 0.80, 0.0);
    let f = Forces {
        n: -6e6,
        m: 600e6,
        v: 500e3,
    };
    let res = check_member(&s, &m, &p, &f, None, &coef);
    for kind in [
        CheckKind::EccentricCompression,
        CheckKind::AxialCompression,
        CheckKind::AxialRatio,
        CheckKind::Shear,
        CheckKind::ShearSection,
        CheckKind::MinReinforcement,
        CheckKind::Detailing,
    ] {
        let c = res.checks.iter().find(|c| c.kind == kind).unwrap();
        assert!(c.ratio.is_finite() && c.ratio > 0.0, "{kind:?}: {c:?}");
    }
    let ar = res
        .checks
        .iter()
        .find(|c| c.kind == CheckKind::AxialRatio)
        .unwrap();
    close(ar.ratio, axial_ratio(&s, &m, &coef, 6e6) / 0.80, 1e-12);
    // ρa = 16320/360000 = 4.53% ≥ 4%; ρs = 1.09% ≥ 0.8%: OK.
    let mr = res
        .checks
        .iter()
        .find(|c| c.kind == CheckKind::MinReinforcement)
        .unwrap();
    assert!(mr.ok(), "{mr:?}");
    // Shape cover exactly 100 mm: detailing ratio driven by cover.
    let det = res
        .checks
        .iter()
        .find(|c| c.kind == CheckKind::Detailing)
        .unwrap();
    assert!(det.ratio >= 1.0 - 1e-9 && det.ratio < 1.2, "{det:?}");
}

#[test]
fn magnification_and_design_mode() {
    let (s, m, mut p) = (sec(), mat(), par());
    let coef = Coefficients::default();
    p.l0x = 9000.0;
    p.l0y = 9000.0;
    let f = Forces {
        n: -6e6,
        m: 600e6,
        v: 0.0,
    };
    let plain = check_member(&s, &m, &p, &f, None, &coef);
    let magn = check_member(&s, &m, &p, &f, Some((300e6, 600e6)), &coef);
    let ratio = |r: &MemberResult| {
        r.checks
            .iter()
            .find(|c| c.kind == CheckKind::EccentricCompression)
            .unwrap()
            .ratio
    };
    assert!(ratio(&magn) > ratio(&plain), "ηns must magnify");
    // Design mode: M = 1400 kN·m at N = 0 needs more than 1963 mm².
    p.design_mode = true;
    p.l0x = 3600.0;
    p.l0y = 3600.0;
    let f2 = Forces {
        n: 0.0,
        m: 1400e6,
        v: 900e3,
    };
    let res = check_member(&s, &m, &p, &f2, None, &coef);
    assert!(!res.required.insufficient);
    assert!(res.required.as_bot > 1963.0, "{:?}", res.required);
    close(res.required.as_bot, res.required.as_top, 1e-9);
    // Recheck with the required steel: flexure ratio ≈ 1.
    p.as_bot = res.required.as_bot;
    p.as_top = res.required.as_top;
    p.design_mode = false;
    let res2 = check_member(&s, &m, &p, &f2, None, &coef);
    let flex = res2
        .checks
        .iter()
        .find(|c| c.kind == CheckKind::Flexure)
        .unwrap();
    close(flex.ratio, 1.0, 1e-6);
    // Required stirrups positive when V exceeds concrete+web.
    assert!(res.required.av_s >= 0.0);
}

#[test]
fn provenance_all_partial() {
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 34);
    assert!(prov.iter().all(|q| q.status == VerificationStatus::Partial));
    let mut keys: Vec<_> = prov.iter().map(|q| q.key).collect();
    keys.sort_unstable();
    keys.dedup();
    assert_eq!(keys.len(), prov.len(), "duplicate provenance keys");
}
