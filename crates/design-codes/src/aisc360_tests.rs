use super::*;
use crate::steel_member::{PlateDims, plastic_moduli, torsion_estimate, warping_estimate};

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

/// H400×200×8×13 plate section (mm), A992.
fn h400() -> MemberSection {
    let dims = PlateDims {
        h: 400.0,
        b: 200.0,
        tw: 8.0,
        tf: 13.0,
    };
    let a = 8192.0;
    let i_major = 229_648_682.7;
    let i_minor = 17_349_290.7;
    let (z_major, z_minor) = plastic_moduli(ShapeKind::I, &dims);
    MemberSection {
        kind: ShapeKind::I,
        dims,
        a,
        a_net: a,
        i_major,
        i_minor,
        s_major: i_major / 200.0,
        s_minor: i_minor / 100.0,
        z_major,
        z_minor,
        j: torsion_estimate(ShapeKind::I, &dims),
        cw: warping_estimate(ShapeKind::I, &dims, i_minor),
        aw_major: 0.0,
        aw_minor: 0.0,
        rolled: true,
    }
}

fn params() -> MemberParams {
    MemberParams {
        kl_major: 3600.0,
        kl_minor: 3600.0,
        lb: 3600.0,
        length: 3600.0,
        cb: 1.0,
        u_shear_lag: 1.0,
        block_anv: 0.0,
        block_ant: 0.0,
        block_agv: 0.0,
        block_ubs: 1.0,
        class_override: None,
    }
}

#[test]
fn grades_and_spellings() {
    assert_eq!(grade("A36").unwrap().fy, 248.2);
    assert_eq!(grade("A572-50").unwrap().name, "A572 Gr.50");
    assert_eq!(grade("A992").unwrap().fu, 448.2);
    assert!(grade("S355").is_none());
}

#[test]
fn column_curve_values_and_continuity() {
    let c = Coefficients::default();
    // Fcr (MPa) at Fy = 344.7 MPa, independent arithmetic.
    for (kl_r, fcr) in [
        (50.0, 287.13),
        (80.0, 215.92),
        (100.0, 165.96),
        (150.0, 76.94),
        (200.0, 43.28),
    ] {
        approx(fcr_column(kl_r, 344.7, &c), fcr, 0.05);
    }
    // Boundary KL/r = 4.71√(E/Fy): both branches agree.
    let lim = 4.71 * (200_000.0f64 / 344.7).sqrt();
    approx(
        fcr_column(lim - 1e-6, 344.7, &c),
        fcr_column(lim + 1e-6, 344.7, &c),
        1e-3,
    );
    approx(fcr_column(0.0, 344.7, &c), 344.7, 1e-12);
}

#[test]
fn w10x49_matches_manual_table_4_1() {
    // Published check: AISC Manual Table 4-1, W10×49 (Ag = 14.4 in²,
    // ry = 2.54 in), KL = 20 ft, Fy = 50 ksi → φPn = 338 kips.
    let c = Coefficients::default();
    let kl_r = 20.0 * 304.8 / (2.54 * 25.4);
    let fcr = fcr_column(kl_r, 344.7, &c);
    let phi_pn_kips = 0.9 * fcr * (14.4 * 645.16) / 4448.22;
    approx(phi_pn_kips, 338.0, 1.5);
}

#[test]
fn classification_boundaries() {
    let c = Coefficients::default();
    let fy = 344.7;
    let s = (200_000.0f64 / fy).sqrt();
    // Flange λ exactly at λpf = 0.38√(E/Fy) is compact; just above is not.
    let mut sec = h400();
    let lam_pf = 0.38 * s;
    sec.dims.b = sec.dims.tw + 2.0 * lam_pf * sec.dims.tf;
    assert_eq!(classify(&sec, fy, &c).flange, ElementClass::Compact);
    sec.dims.b *= 1.01;
    assert_eq!(classify(&sec, fy, &c).flange, ElementClass::Noncompact);
    // Web λpw = 3.76√(E/Fy), λrw = 5.70√(E/Fy).
    let mut sec = h400();
    sec.dims.h = 2.0 * sec.dims.tf + 3.76 * s * sec.dims.tw;
    assert_eq!(classify(&sec, fy, &c).web, ElementClass::Compact);
    sec.dims.h = 2.0 * sec.dims.tf + 5.70 * s * sec.dims.tw * 1.01;
    assert_eq!(classify(&sec, fy, &c).web, ElementClass::Slender);
    // H400 flange (200−8)/2/13 = 7.38 ≤ 0.38·24.09 = 9.15 compact;
    // web 374/8 = 46.75 ≤ 3.76·24.09 = 90.6 compact.
    let cl = classify(&h400(), fy, &c);
    assert_eq!(cl.overall(), ElementClass::Compact);
    assert!(!cl.flange_slender_comp);
    // Web in compression: λ = 46.75 > λr = 1.49√(E/Fy) = 35.89 → slender (E7).
    assert!(cl.web_slender_comp);
}

#[test]
fn hand_check_column_and_beam() {
    let c = Coefficients::default();
    let sec = h400();
    // Column: KL = 3.6 m both axes, minor governs KL/r = 78.23,
    // Fcr = 220.39 MPa; web slender in compression → E7 Ae = 8111 mm²,
    // φPn = 1608.9 kN, Pn/Ω = 1070.5 kN.
    let f = MemberForces {
        n: -1_000_000.0,
        ..Default::default()
    };
    let r = check_member(&sec, &params(), &f, 344.7, 448.2, Method::Lrfd, None, &c);
    let comp = r
        .checks
        .iter()
        .find(|x| x.kind == "aisc.compression")
        .unwrap();
    approx(comp.capacity / 1000.0, 1608.9, 1.0);
    approx(comp.ratio, 1000.0 / 1608.9, 0.001);
    let r_asd = check_member(&sec, &params(), &f, 344.7, 448.2, Method::Asd, None, &c);
    let comp_asd = r_asd
        .checks
        .iter()
        .find(|x| x.kind == "aisc.compression")
        .unwrap();
    approx(comp_asd.capacity / 1000.0, 1070.5, 1.0);
    // Beam I500×200×10×16, Lb = 3.75 m, Cb = 1: Lp = 1862, Lr = 5443,
    // Mn = 575.9 kN·m (inelastic LTB), φMn = 518.3 kN·m.
    let dims = PlateDims {
        h: 500.0,
        b: 200.0,
        tw: 10.0,
        tf: 16.0,
    };
    let (z_major, z_minor) = plastic_moduli(ShapeKind::I, &dims);
    let beam = MemberSection {
        kind: ShapeKind::I,
        dims,
        a: 11_080.0,
        a_net: 11_080.0,
        i_major: 460_365_493.3,
        i_minor: 21_365_333.3,
        s_major: 1_841_462.0,
        s_minor: 213_653.3,
        z_major,
        z_minor,
        j: torsion_estimate(ShapeKind::I, &dims),
        cw: warping_estimate(ShapeKind::I, &dims, 21_365_333.3),
        aw_major: 0.0,
        aw_minor: 0.0,
        rolled: true,
    };
    let mp = 344.7 * z_major;
    let (mn, lp, lr) = mn_ltb_i(&beam, 344.7, 3750.0, 1.0, mp, &c);
    approx(lp, 1861.9, 1.0);
    approx(lr, 5442.5, 2.0);
    approx(mn / 1e6, 575.87, 0.1);
    let (mn2, _, _) = mn_ltb_i(&beam, 344.7, 7500.0, 1.0, mp, &c);
    approx(mn2 / 1e6, 272.21, 0.1); // elastic LTB
    let (mn3, _, _) = mn_ltb_i(&beam, 344.7, 1500.0, 1.0, mp, &c);
    approx(mn3, mp, 1.0); // Lb ≤ Lp
}

#[test]
fn tension_rupture_block_shear_and_combined() {
    let c = Coefficients::default();
    let mut sec = h400();
    sec.a_net = 0.85 * sec.a;
    let mut par = params();
    par.u_shear_lag = 0.9;
    par.block_anv = 2000.0;
    par.block_ant = 1000.0;
    par.block_agv = 2600.0;
    let f = MemberForces {
        n: 500_000.0,
        m_major: 100e6,
        ..Default::default()
    };
    let r = check_member(&sec, &par, &f, 344.7, 448.2, Method::Lrfd, None, &c);
    let get = |k: &str| r.checks.iter().find(|x| x.kind == k).unwrap();
    // Yielding φPn = 0.9·344.7·8192 = 2541.4 kN.
    approx(get("aisc.tension_yielding").capacity / 1000.0, 2541.4, 0.5);
    // Rupture φPn = 0.75·448.2·0.9·0.85·8192 = 2106.6 kN.
    approx(get("aisc.tension_rupture").capacity / 1000.0, 2106.6, 0.5);
    // Block shear Rn = min(0.6·448.2·2000 + 448.2·1000,
    // 0.6·344.7·2600 + 448.2·1000) = min(986.0, 986.1) kN → φRn 739.5.
    approx(get("aisc.block_shear").capacity / 1000.0, 739.5, 0.5);
    assert!(get("aisc.combined").ratio > 0.0);
    assert_eq!(get("aisc.combined").clause, "H1-1a"); // Pr/Pc ≥ 0.2
}

#[test]
fn shear_cv1_branches_and_rolled_i() {
    let c = Coefficients::default();
    let lim = (5.34 * 200_000.0f64 / 344.7).sqrt();
    approx(cv1(1.10 * lim, 344.7, &c), 1.0, 1e-9);
    approx(cv1(1.37 * lim, 344.7, &c), 1.10 / 1.37, 1e-9);
    let h_tw = 200.0;
    approx(
        cv1(h_tw, 344.7, &c),
        1.51 * 5.34 * 200_000.0 / (h_tw * h_tw * 344.7),
        1e-9,
    );
    // Rolled I, h/tw = 46.75 ≤ 2.24√(E/Fy) = 53.96 → φv = 1.0, Cv = 1.
    let f = MemberForces {
        v_major: 300_000.0,
        ..Default::default()
    };
    let r = check_member(&h400(), &params(), &f, 344.7, 448.2, Method::Lrfd, None, &c);
    let sh = r
        .checks
        .iter()
        .find(|x| x.kind == "aisc.shear_major")
        .unwrap();
    assert_eq!(sh.clause, "G2.1(a)");
    // Vn = 0.6·344.7·400·8 = 661.8 kN.
    approx(sh.capacity / 1000.0, 661.8, 0.5);
}

#[test]
fn cb_from_moment_diagrams() {
    let c = Coefficients::default();
    approx(cb_from_moments(100.0, 100.0, 100.0, &c), 1.0, 1e-9); // uniform
    // Triangular (0, 50, 100): Cb = 12.5·100/(250+3·25+4·50+3·75) = 1.667.
    approx(cb_from_moments(0.0, 50.0, 100.0, &c), 1.667, 0.01);
    // Parabolic UDL (0, 100, 0): quarter moments 75 → Cb = 1.136.
    approx(cb_from_moments(0.0, 100.0, 0.0, &c), 1.136, 0.01);
}
