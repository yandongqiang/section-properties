//! Hand-calculation checks of the JTG 3362-2018 design functions.
//! Every expected number below was computed independently by hand
//! (calculator / python) from the code equations quoted in the comments.

use super::*;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn material_tables() {
    let c50 = ConcreteDesign::jtg3362(50.0);
    assert_eq!(
        (c50.fck, c50.ftk, c50.fcd, c50.ftd, c50.ec),
        (32.4, 2.65, 22.4, 1.83, 3.45e4)
    );
    let c40 = ConcreteDesign::jtg3362(40.0);
    assert_eq!(
        (c40.fck, c40.ftk, c40.fcd, c40.ftd),
        (26.8, 2.40, 18.4, 1.65)
    );
    // Interpolated C42: fcd = 18.4 + 0.4·(20.5 − 18.4).
    assert!(close(ConcreteDesign::jtg3362(42.0).fcd, 19.24, 1e-12));
    assert!(ConcreteDesign::is_table_grade(55.0) && !ConcreteDesign::is_table_grade(42.0));
    assert_eq!(TendonSteel::Strand.fpd(1860.0), Some(1260.0));
    assert_eq!(TendonSteel::Wire.fpd(1770.0), Some(1200.0));
    assert_eq!(TendonSteel::ThreadedBar.fpd(930.0), Some(770.0));
    assert_eq!(TendonSteel::Strand.fpd(1800.0), None);
    assert_eq!(
        (
            RebarGrade::Hrb500.fsd(),
            RebarGrade::Hrb500.fsd_c(),
            RebarGrade::Hrb500.fsv()
        ),
        (415.0, 400.0, 330.0)
    );
    assert_eq!(RebarGrade::Hpb300.es(), 2.1e5);
    // Table 5.2.1 / 5.1.4 / §5.1.5 / §6.5.3.
    assert_eq!(RebarGrade::Hrb400.xi_b(50.0), 0.53);
    assert_eq!(RebarGrade::Hrb400.xi_b(60.0), 0.51);
    assert_eq!(TendonSteel::Strand.xi_b(80.0), 0.35);
    assert!(close(beta_block(60.0), 0.78, 1e-12));
    assert!(close(beta_block(80.0), 0.74, 1e-12));
    assert!(close(eps_cu(65.0), 0.00315, 1e-12));
    assert_eq!(eta_theta(35.0), 1.60);
    assert!(close(eta_theta(60.0), 1.40, 1e-12));
    assert!(close(eta_theta(80.0), 1.35, 1e-12));
    assert_eq!(DesignCoefficients::provenance().len(), 66);
}

#[test]
fn gross_properties_rectangle_and_tee() {
    let r = DesignSection::rectangle(300.0, 600.0).gross();
    assert!(close(r.area, 180_000.0, 1e-12));
    assert!(close(r.yc, 300.0, 1e-12));
    assert!(close(r.inertia, 300.0 * 600f64.powi(3) / 12.0, 1e-12));
    assert!(close(r.s0, 300.0 * 300.0 * 150.0, 1e-12));
    assert!(close(r.b_centroid, 300.0, 1e-6));
    // T 200×800 web, flange 600×100: A = 200·700 + 600·100 = 200 000;
    // yc = (140 000·350 + 60 000·750)/200 000 = 470.
    let t = DesignSection::tee(200.0, 800.0, 600.0, 100.0).gross();
    assert!(close(t.area, 200_000.0, 1e-12));
    assert!(close(t.yc, 470.0, 1e-12));
    // S0 above the centroid: flange 60 000·(750−470) + web 200·230·115.
    assert!(close(t.s0, 60_000.0 * 280.0 + 200.0 * 230.0 * 115.0, 1e-9));
    assert!(close(t.b_centroid, 200.0, 1e-6));
}

#[test]
fn notional_thickness() {
    // 2A/u = 2·180 000 / 1800 = 200 mm.
    assert!(close(
        DesignSection::rectangle(300.0, 600.0).notional_thickness(1.0),
        200.0,
        1e-12
    ));
    // 1000×1000 box with a 600×600 hole: A = 640 000; u = 4000 + f·2400.
    let mut b = DesignSection::rectangle(1000.0, 1000.0);
    b.holes.push(vec![
        [200.0, 200.0],
        [800.0, 200.0],
        [800.0, 800.0],
        [200.0, 800.0],
    ]);
    assert!(close(
        b.notional_thickness(1.0),
        1_280_000.0 / 6400.0,
        1e-12
    ));
    assert!(close(
        b.notional_thickness(0.5),
        1_280_000.0 / 5200.0,
        1e-12
    ));
    assert!(close(b.notional_thickness(0.0), 320.0, 1e-12));
}

fn rc(as_t: f64, a_s: f64) -> SectionSteel {
    SectionSteel {
        as_t,
        a_s,
        rebar: RebarGrade::Hrb400,
        fpd: 1260.0,
        fpd_c: 390.0,
        ..Default::default()
    }
}

#[test]
fn flexure_rectangular_rc() {
    // 300×600, 3Φ25 (1473 mm²) HRB400, as = 40, C30 (fcd 13.8):
    // x = 330·1473/(13.8·300) = 117.413 mm; Mu = fsd·As(h0 − x/2)
    // = 243.674 kN·m; ξb·h0 = 0.53·560 = 296.8 ≥ x.
    let r = flexural_capacity(
        &DesignSection::rectangle(300.0, 600.0),
        &rc(1473.0, 40.0),
        13.8,
        30.0,
    );
    assert!(close(r.x, 117.413_043_478, 1e-8), "{}", r.x);
    assert!(close(r.mu, 243_673_746.85, 1e-8), "{}", r.mu);
    assert!(r.x_ok && !r.small_x && !r.web_in_compression);
    assert_eq!(r.xi_b, 0.53);
}

#[test]
fn flexure_tee_web_in_compression_eq_5_2_3() {
    // T: b 200, h 800, b'f 600, h'f 100; As 4000 HRB400 at 60; C40.
    // fsd·As = 1.32e6 > fcd·b'f·h'f = 1.104e6 → Eq. 5.2.3-3:
    // 200x + 400·100 = 1.32e6/18.4 → x = 158.696; Mu (5.2.3-2) =
    // 18.4[200x(740 − x/2) + 400·100(740 − 50)] = 893.661 kN·m.
    let r = flexural_capacity(
        &DesignSection::tee(200.0, 800.0, 600.0, 100.0),
        &rc(4000.0, 60.0),
        18.4,
        40.0,
    );
    assert!(close(r.x, 158.695_652, 1e-7), "{}", r.x);
    assert!(close(r.mu, 893_660_869.57, 1e-8), "{}", r.mu);
    assert!(r.web_in_compression);
}

#[test]
fn flexure_psc_tee_flange_only() {
    // PSC T: b 200, h 1200, b'f 1600, h'f 150; Ap 2800 (fpd 1260) at 100,
    // As 1000 (330) at 50; C50 fcd 22.4.  ΣfA = 3.858e6 ≤ 22.4·1600·150 =
    // 5.376e6 → rectangle b'f (5.2.3-1).  a = 95.723, h0 = 1104.277,
    // x = 3.858e6/(22.4·1600) = 107.645; Mu = 4052.653 kN·m; ξb = 0.40
    // (smallest of strand 0.40 / HRB400 0.53, Table 5.2.1 note 1).
    let st = SectionSteel {
        ap_t: 2800.0,
        a_p: 100.0,
        tendon: TendonSteel::Strand,
        ..rc(1000.0, 50.0)
    };
    let r = flexural_capacity(
        &DesignSection::tee(200.0, 1200.0, 1600.0, 150.0),
        &st,
        22.4,
        50.0,
    );
    assert!(close(r.h0, 1_104.276_827, 1e-8));
    assert!(close(r.x, 107.645_089, 1e-7), "{}", r.x);
    assert!(close(r.mu, 4_052_652_622.8, 1e-8), "{}", r.mu);
    assert_eq!(r.xi_b, 0.40);
    assert!(!r.web_in_compression);
}

#[test]
fn flexure_small_x_eq_5_2_4() {
    // Symmetric 1473 / 1473 mm² at 40: x = 0 < 2a's → Eq. 5.2.4-2:
    // Mu = fsd·As(h − as − a's) = 330·1473·520 = 252.767 kN·m.
    let st = SectionSteel {
        as_c: 1473.0,
        a_s_c: 40.0,
        ..rc(1473.0, 40.0)
    };
    let r = flexural_capacity(&DesignSection::rectangle(300.0, 600.0), &st, 13.8, 30.0);
    assert!(r.small_x);
    assert!(close(r.mu, 252_766_800.0, 1e-10), "{}", r.mu);
    // Wide flange (T 2000 × 150 on a 300 web, h 1200): x ≪ 2a's, Eq. 5.2.4
    // (330·1473·(1200−80)) = 544.40 kN·m is smaller than ignoring A's:
    // x = 330·1473/(13.8·2000) = 17.612, Mu = 486 090·(1160 − 8.806)
    // = 559.58 kN·m → the larger governs.
    let r = flexural_capacity(
        &DesignSection::tee(300.0, 1200.0, 2000.0, 150.0),
        &st,
        13.8,
        30.0,
    );
    assert!(!r.small_x && close(r.x, 17.611_956_5, 1e-7), "{r:?}");
    assert!(
        close(r.mu, 486_090.0 * (1160.0 - 17.611_956_5 / 2.0), 1e-9),
        "{}",
        r.mu
    );
}

#[test]
fn shear_eq_5_2_9() {
    // b 200, h0 740, C40, α = 1 / 1.25 / 1.1, Ap + As = 3800 → P = 2.57
    // → 2.5; Φ12 2 legs (226) @200 HRB400 (330): ρsv = 0.00565;
    // Vcs = 0.45e-3·1.375·200·740·√[(2+1.5)·√40·0.00565·330] = 588.311 kN.
    // Vpb = 0.75e-3·1260·2800·sin 5° = 230.614 kN.
    // 5.2.11: 0.51e-3·√40·200·740 = 477.377 kN; 5.2.12: 0.5e-3·1.25·1.65
    // ·200·740 = 152.625 kN.
    let s = ShearInput {
        b: 200.0,
        h0: 740.0,
        fcu_k: 40.0,
        ftd: 1.65,
        alpha1: 1.0,
        alpha2: 1.25,
        alpha3: 1.1,
        a_long: 3800.0,
        asv: 226.0,
        sv: 200.0,
        fsv: 330.0,
        apv: 0.0,
        sp: 0.0,
        fpv: 0.0,
        apb_sin: 2800.0 * 5f64.to_radians().sin(),
        fpd: 1260.0,
        asb_sin: 0.0,
        fsd: 330.0,
        slab: false,
    };
    let r = shear_capacity(&s, &DesignCoefficients::default());
    assert_eq!(r.p, 2.5);
    assert!(close(r.rho_sv, 0.00565, 1e-12));
    assert!(close(r.vcs, 588_311.233_6, 1e-8), "{}", r.vcs);
    assert!(close(r.vpb, 230_614.095_3, 1e-8), "{}", r.vpb);
    assert!(close(r.v_upper, 477_377.435_6, 1e-8), "{}", r.v_upper);
    assert!(close(r.v_lower, 152_625.0, 1e-10), "{}", r.v_lower);
}

#[test]
fn crack_resistance_and_principal() {
    let c = DesignCoefficients::default();
    // Full PSC precast: σst = 8 ≤ 0.85·10 = 8.5 OK.
    let (f, l) = normal_crack(MemberClass::Full, true, 8.0, 5.0, 10.0, 2.65, &c);
    assert!(close(f.unwrap().capacity, 8.5, 1e-12) && f.unwrap().ok() && l.is_none());
    // Cast-in-place: 8 − 0.8·10 = 0 → OK (boundary).
    let (f, _) = normal_crack(MemberClass::Full, false, 8.0, 5.0, 10.0, 2.65, &c);
    assert!(f.unwrap().ok());
    // Type A: 12 > 10 + 0.7·2.65 = 11.855 → NG; long term 5 ≤ 10 OK.
    let (f, l) = normal_crack(MemberClass::TypeA, true, 12.0, 5.0, 10.0, 2.65, &c);
    assert!(!f.unwrap().ok() && close(f.unwrap().capacity, 11.855, 1e-12));
    assert!(l.unwrap().ok());
    // σcx 5, σcy 0, τ 2: σtp = −(2.5 − √10.25) = 0.70156, σcp = 5.70156.
    let (tp, cp) = principal(5.0, 0.0, 2.0);
    assert!(close(tp, 0.701_562_118_7, 1e-9) && close(cp, 5.701_562_118_7, 1e-9));
    assert!(close(
        tp_limit(MemberClass::Full, false, 2.65, &c),
        0.4 * 2.65,
        1e-12
    ));
    assert!(close(
        tp_limit(MemberClass::TypeA, true, 2.65, &c),
        0.7 * 2.65,
        1e-12
    ));
}

#[test]
fn crack_width_rc() {
    // Ms 150 kN·m, As 1473, h0 560: σss = 150e6/(0.87·1473·560) = 209.017.
    // ρte = 1473/(2·40·300) = 0.0614; Ml/Ms = 0.6 → C2 = 1.3;
    // Wcr = 1.3·209.017/2e5·(30 + 25)/(0.36 + 1.7·0.061375) = 0.16093 mm.
    let c = DesignCoefficients::default();
    let s = sigma_ss_rc(150e6, 1473.0, 560.0, &c);
    assert!(close(s, 209.016_818_3, 1e-9));
    let w = crack_width(
        &CrackInput {
            c1: 1.0,
            c3: 1.0,
            ml_over_ms: 0.6,
            sigma_ss: s,
            es: 2.0e5,
            cover: 30.0,
            d: 25.0,
            rho_te: 1473.0 / (2.0 * 40.0 * 300.0),
        },
        &c,
    );
    assert!(close(w, 0.160_925_000_8, 1e-8), "{w}");
    assert_eq!(crack_limit(1), (0.20, Some(0.10)));
    assert_eq!(crack_limit(5), (0.10, None));
    // Type B without prestress force falls back to the RC lever arm.
    assert!(close(
        sigma_ss_type_b(150e6, 0.0, 0.0, 1473.0, 560.0, 0.0),
        s,
        1e-12
    ));
    // Type B: Np0 = 1e6 N at ep = 0 (centroid of steel), Ms = 500 kN·m,
    // h0 = 1000, γ'f = 0: e = 500 mm, z = (0.87 − 0.12·4)·1000 = 390;
    // σss = (5e8 − 1e6·390)/(3000·390) = 94.017 MPa.
    assert!(close(
        sigma_ss_type_b(5e8, 1e6, 0.0, 3000.0, 1000.0, 0.0),
        94.017_094,
        1e-7
    ));
}

#[test]
fn cracked_section_and_stiffness() {
    // 300×600 RC, As 1473 at depth 560, n = 2e5/3e4: closed form
    // b·x²/2 = n·As(h0 − x) → x = 161.516 mm, Icr = b x³/3 + n As (h0−x)² =
    // 1.98067e9 mm⁴.
    let sec = DesignSection::rectangle(300.0, 600.0);
    let (xn, icr) = cracked_section(&sec, &[(1473.0, 560.0, 2.0e5 / 3.0e4)]);
    assert!(close(xn, 161.516_002_4, 1e-7), "{xn}");
    assert!(close(icr, 1_980_666_417.6, 1e-7), "{icr}");
    // Eq. 6.5.2-1: Mcr/Ms = 0.5 → B = B0/(0.25 + 0.75·B0/Bcr).
    let (b0, bcr) = (4.0, 1.0);
    assert!(close(
        stiffness_rc(b0, bcr, 50.0, 100.0),
        4.0 / (0.25 + 3.0),
        1e-12
    ));
    assert_eq!(stiffness_rc(b0, bcr, 150.0, 100.0), b0);
    // Type B: Ms/(Mcr/B0 + (Ms−Mcr)/Bcr) = 100/(12.5 + 50) = 1.6.
    assert!(close(stiffness_type_b(b0, bcr, 50.0, 100.0), 1.6, 1e-12));
    assert_eq!(precamber_psc(10.0, 12.0), 0.0);
    assert_eq!(precamber_psc(10.0, 4.0), 6.0);
}

#[test]
fn construction_tension() {
    let c = DesignCoefficients::default();
    assert_eq!(construction_tension_limit(0.001, 2.0, &c), 0.0);
    assert!(close(
        construction_tension_limit(0.002, 2.0, &c),
        1.4,
        1e-12
    ));
    // ρ = 0.3 % → (0.70 + 0.5·0.45) f'tk = 0.925·2.
    assert!(close(
        construction_tension_limit(0.003, 2.0, &c),
        1.85,
        1e-12
    ));
    assert!(close(construction_tension_limit(0.01, 2.0, &c), 2.3, 1e-12));
    // Inverse form (P10 follow-up): required ρ for σtct, f'tk = 2.0 MPa.
    assert_eq!(construction_tension_required_rho(-0.5, 2.0, &c), Some(0.0));
    assert_eq!(construction_tension_required_rho(1.0, 2.0, &c), Some(0.002));
    assert!(close(
        construction_tension_required_rho(1.85, 2.0, &c).unwrap(),
        0.003,
        1e-12
    ));
    assert!(close(
        construction_tension_required_rho(2.3, 2.0, &c).unwrap(),
        0.004,
        1e-12
    ));
    assert_eq!(construction_tension_required_rho(2.31, 2.0, &c), None);
    // Round trip with the limit form.
    for rho in [0.002, 0.0025, 0.0033, 0.004] {
        let s = construction_tension_limit(rho, 2.0, &c);
        assert!(close(
            construction_tension_required_rho(s, 2.0, &c).unwrap(),
            rho,
            1e-12
        ));
    }
    let (fck, ftk) = ConcreteDesign::construction(40.0);
    assert_eq!((fck, ftk), (26.8, 2.40));
}

#[test]
fn flipped_section_for_hogging() {
    let t = DesignSection::tee(200.0, 800.0, 600.0, 100.0);
    let f = t.flipped().gross();
    assert!(close(f.area, 200_000.0, 1e-12));
    // Flange now at the bottom: block at the top is the 200 web.
    let (a, d) = t.flipped().block(50.0);
    assert!(close(a, 10_000.0, 1e-9) && close(d, 25.0, 1e-9));
}

#[test]
fn torsion_rectangle_hand_check() {
    // 400×600 solid, inset 40: Wt = 400²(3·600−400)/6 = 37.333e6 mm³,
    // Acor = 320·520 = 166400, ucor = 1680.
    let sec = DesignSection::rectangle(400.0, 600.0);
    let p = torsion_props(&sec, 40.0);
    assert!(!p.box_like);
    assert!(close(p.wt, 37.333_333e6, 1e-6));
    assert!(close(p.acor, 166_400.0, 1e-12) && close(p.ucor, 1680.0, 1e-12));
    // C50 ftd = 1.83, Ast1 = 100 @ 200, fsv = 330, Astl = 2000, fsd = 330:
    // ζ = 330·2000·200/(330·100·1680) = 2.381 → clamped 1.7.
    // Tu,conc = 0.35·1.83·37.333e6 = 23.913e6 N·mm.
    // Tu,steel = 1.2·√1.7·330·(100/200)·166400 = 42.958e6 N·mm.
    let c = DesignCoefficients::default();
    let r = torsion_capacity(
        &p,
        &TorsionInput {
            ftd: 1.83,
            fcu_k: 50.0,
            ast1: 100.0,
            sv: 200.0,
            fsv: 330.0,
            astl: 2000.0,
            fsd: 330.0,
            sigma_pc: 0.0,
            beta_t: 1.0,
        },
        &c,
    );
    assert!(close(r.zeta, 1.7, 1e-12));
    assert!(close(r.tu_conc, 23.913e6, 1e-3), "{}", r.tu_conc);
    assert!(close(r.tu_steel, 42.958e6, 1e-3), "{}", r.tu_steel);
    assert!(close(r.tu, 66.871e6, 1e-3), "{}", r.tu);
    // Section limit 0.51·√50 = 3.606 MPa; ρsv = 200/(200·400) = 0.0025,
    // ρsv,min = 0.24·1.83/330 = 0.001331.
    assert!(close(r.section_limit, 3.606, 1e-3));
    assert!(close(r.rho_sv, 0.0025, 1e-12));
    assert!(close(r.rho_sv_min, 0.001331, 1e-3));
    // Prestress term: 0.05·5·37.333e6 = 9.333e6.
    let r2 = torsion_capacity(
        &p,
        &TorsionInput {
            sigma_pc: 5.0,
            ..TorsionInput {
                ftd: 1.83,
                fcu_k: 50.0,
                ast1: 100.0,
                sv: 200.0,
                fsv: 330.0,
                astl: 2000.0,
                fsd: 330.0,
                sigma_pc: 0.0,
                beta_t: 1.0,
            }
        },
        &c,
    );
    assert!(close(r2.tu_prestress, 9.333e6, 1e-3));
    // βt: V = 200 kN, T = 50 kN·m, b·h0 = 400·550:
    // 1.5/(1+0.5·200e3·37.333e6/(50e6·400·550)) = 1.5/1.3394 = 1.120 → 1.0.
    assert!(close(
        shear_torsion_beta(200e3, 50e6, p.wt, 400.0, 550.0, &c),
        1.0,
        1e-12
    ));
    // V = 600 kN: 1.5/(1+1.0182) = 0.7432.
    assert!(close(
        shear_torsion_beta(600e3, 50e6, p.wt, 400.0, 550.0, &c),
        0.7432,
        1e-3
    ));
}

#[test]
fn torsion_box_geometry() {
    // Box 2000×1500, hole 1600×1100 (walls 200): Wt = rect(2000,1500)
    // − rect(1600,1100) = 1500²(6000−1500)/6 − 1100²(4800−1100)/6
    // = 1.6875e9 − 0.74617e9 = 0.94133e9; Acor = 1800·1300 = 2.34e6.
    let sec = DesignSection {
        outer: vec![[0.0, 0.0], [2000.0, 0.0], [2000.0, 1500.0], [0.0, 1500.0]],
        holes: vec![vec![
            [200.0, 200.0],
            [1800.0, 200.0],
            [1800.0, 1300.0],
            [200.0, 1300.0],
        ]],
    };
    let p = torsion_props(&sec, 50.0);
    assert!(p.box_like && close(p.tw_min, 200.0, 1e-12));
    assert!(close(p.wt, 0.941_333e9, 1e-6), "{}", p.wt);
    assert!(close(p.acor, 2.34e6, 1e-12) && close(p.ucor, 6200.0, 1e-12));
}

fn nm_fixture() -> (DesignSection, NmInput) {
    // 400×600, C40 (fcd 18.4), HRB400 top/bottom As = 1500 @ a = 50.
    let layer = |depth| SteelLayer {
        area: 1500.0,
        depth,
        f_tension: 330.0,
        f_compression: 330.0,
        e_mod: 2.0e5,
        prestress: 0.0,
    };
    (
        DesignSection::rectangle(400.0, 600.0),
        NmInput {
            fcd: 18.4,
            fcu_k: 40.0,
            layers: vec![layer(50.0), layer(550.0)],
        },
    )
}

#[test]
fn nm_interaction_hand_points() {
    let (sec, i) = nm_fixture();
    // c = 300: x = 0.8·300 = 240, Fc = 18.4·400·240 = 1.7664e6 at dc = 120.
    // Top steel εt = 0.0033(50−300)/300 = −0.00275 → −330 (yield, comp.);
    // bottom εt = +0.00275 → +330.  Nc = 1.7664e6 (steel cancels),
    // M = 1.7664e6·180 + 495e3·250 + 495e3·250 = 565.452e6 N·mm.
    let p = nm_point(&sec, &i, 300.0);
    assert!(close(p.nc, 1.7664e6, 1e-9), "{}", p.nc);
    assert!(close(p.m, 565.452e6, 1e-9), "{}", p.m);
    let curve = interaction_curve(&sec, &i, 41);
    // Pure tension −330·3000 = −0.99e6; pure compression
    // 18.4·240000 + 330·3000 = 5.406e6 (block full, steel yielded).
    assert!(close(curve.first().unwrap().nc, -0.99e6, 1e-6));
    assert!(close(curve.last().unwrap().nc, 5.406e6, 1e-6));
    // Capacity at Nc = 1.7664e6 interpolates near the hand point.
    let m = moment_capacity_at(&curve, 1.7664e6).unwrap();
    assert!(close(m, 565.452e6, 0.02), "{m}");
    // Outside the curve: axial failure.
    assert!(moment_capacity_at(&curve, 6.0e6).is_none());
    assert!(moment_capacity_at(&curve, -1.5e6).is_none());
    // Eccentric tension side: at Nc = −0.5e6 capacity is positive.
    assert!(moment_capacity_at(&curve, -0.5e6).unwrap() > 100e6);
}

#[test]
fn nm_prestressed_layer() {
    // Tendon Ap = 1000 at depth 550, σp0 = 1100, fpd = 1260, f'pd = 390:
    // pure tension Nc = −(330·1500 + 1260·1000) = −1.755e6 with the top
    // rebar of the fixture replaced — build explicitly.
    let sec = DesignSection::rectangle(400.0, 600.0);
    let i = NmInput {
        fcd: 18.4,
        fcu_k: 40.0,
        layers: vec![
            SteelLayer {
                area: 1500.0,
                depth: 50.0,
                f_tension: 330.0,
                f_compression: 330.0,
                e_mod: 2.0e5,
                prestress: 0.0,
            },
            SteelLayer {
                area: 1000.0,
                depth: 550.0,
                f_tension: 1260.0,
                f_compression: 390.0,
                e_mod: 1.95e5,
                prestress: 1100.0,
            },
        ],
    };
    let curve = interaction_curve(&sec, &i, 41);
    assert!(close(curve.first().unwrap().nc, -1.755e6, 1e-6));
    // Pure compression: tendon still in tension
    // (1100 − 1.95e5·0.0033·(20·600−550)/(20·600) ≈ 1100−614 = 486 > 0),
    // so Nc,max < 18.4·240000 + 330·1500 = 4.911e6.
    let nmax = curve.last().unwrap().nc;
    assert!(nmax < 4.911e6 && nmax > 4.2e6, "{nmax}");
}

#[test]
fn magnification_and_phi_hand() {
    let c = DesignCoefficients::default();
    // l0/h = 10, e0/h0 = 0.5, ζ1 = min(1, 0.5·18.4·240000/1.7664e6 = 1.25)
    // = 1, ζ2 = min(1, 1.15−0.1) = 1: η = 1 + 100/(1400·0.5) = 1.142857.
    let eta = magnification_eta(6000.0, 600.0, 550.0, 275.0, 1.7664e6, 18.4, 240_000.0, &c);
    assert!(close(eta, 1.142_857, 1e-6), "{eta}");
    // Short column l0/h = 4: η = 1 + 16/700 = 1.022857.
    let eta2 = magnification_eta(2400.0, 600.0, 550.0, 275.0, 1.7664e6, 18.4, 240_000.0, &c);
    assert!(close(eta2, 1.022_857, 1e-6));
    // Tension / zero eccentricity: no magnification.
    assert_eq!(
        magnification_eta(6000.0, 600.0, 550.0, 275.0, -1.0, 18.4, 240_000.0, &c),
        1.0
    );
    // φ(λ): λ ≤ 8 → 1; λ = 14 → 1/(1+0.004·6^1.8) = 0.9093;
    // λ = 20 → 1/(1+0.004·12^1.8) = 0.7406.
    assert_eq!(stability_phi(8.0, &c), 1.0);
    assert!(close(stability_phi(14.0, &c), 0.9087, 1e-3));
    assert!(close(stability_phi(20.0, &c), 0.7406, 1e-3));
}
