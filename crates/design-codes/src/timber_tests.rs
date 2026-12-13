use super::*;
use crate::steel_member::MemberForces;

fn rect(b: f64, h: f64) -> TimberSection {
    TimberSection {
        b,
        h,
        a: b * h,
        a_net: b * h,
        i_major: b * h.powi(3) / 12.0,
        i_minor: h * b.powi(3) / 12.0,
        s_major: b * h * h / 6.0,
        s_minor: h * b * b / 6.0,
        round: false,
    }
}

fn par(l0: f64, lb: f64) -> TimberParams {
    TimberParams {
        l0_major: l0,
        l0_minor: l0,
        lb,
        length: l0,
        lambda_limit: 0.0,
        gb_category: None,
        notch: 0,
    }
}

fn ratio(res: &MemberCheckResult, kind: &str) -> f64 {
    res.checks
        .iter()
        .find(|c| c.kind == kind)
        .unwrap_or_else(|| panic!("missing {kind}"))
        .ratio
}

#[test]
fn gb_grade_table_and_phi_curve() {
    let g = gb_grade("TC13").unwrap();
    assert_eq!(
        (g.fm, g.fc, g.ft, g.fv, g.e),
        (13.0, 12.0, 8.5, 1.5, 10_000.0)
    );
    assert!(gb_grade("TD20").is_none());
    let c = GbCoefficients::default();
    // Default is the verified GB 50005-2017 §5.1.4 form.  TC13 is in
    // the 方木原木 low group: ac=0.95, bc=1.43, cc=5.28, β=1.00,
    // Ek/fck=300 (Table 5.1.4).  λc = 5.28·√300 = 91.45.
    let low = GbMaterialCategory::SawnLogLow;
    assert_eq!(gb_category_for_grade("TC13"), low);
    assert_eq!(
        gb_category_for_grade("TB20"),
        GbMaterialCategory::SawnLogHigh
    );
    assert!((gb_lambda_c(low, &c) - 91.452).abs() < 1e-3);
    // λ=51.96 ≤ λc: φ = 1/(1+51.96²/(1.43·π²·300)) = 0.6106.
    assert!((gb_phi(51.9615, low, &c) - 0.6106).abs() < 1e-3);
    // λ=120 > λc: φ = 0.95·π²·300/120² = 0.1953.
    assert!((gb_phi(120.0, low, &c) - 0.1953).abs() < 1e-3);
    assert!((gb_phi(0.0, low, &c) - 1.0).abs() < 1e-9);
    // Continuity at λc (both branches ≈ 0.3361/0.3363).
    let lc = gb_lambda_c(low, &c);
    assert!((gb_phi(lc - 1e-6, low, &c) - gb_phi(lc + 1e-6, low, &c)).abs() < 1e-3);
    // High group TC15/TC17/TB20: λc = 4.13·√330 = 75.03,
    // φ(60) = 1/(1+60²/(1.96·π²·330)) = 0.6394.
    let high = GbMaterialCategory::SawnLogHigh;
    assert!((gb_lambda_c(high, &c) - 75.025).abs() < 1e-3);
    assert!((gb_phi(60.0, high, &c) - 0.6394).abs() < 1e-3);
    // Table 5.1.4 rows transcribed exactly.
    assert_eq!(
        GbMaterialCategory::DimensionImport.table_5_1_4(),
        (0.88, 2.44, 3.68, 1.03, None)
    );
    assert_eq!(
        GbMaterialCategory::Glulam.table_5_1_4(),
        (0.91, 3.69, 3.45, 1.05, None)
    );
    // Coefficient override wins over the table.
    let co = GbCoefficients {
        phi_ek_fck: 330.0,
        ..c
    };
    assert!(gb_phi(60.0, low, &co) > gb_phi(60.0, low, &c));
    // 2003 segmented form remains selectable: knee continuity near
    // λ=75 (1/(1+(75/80)²)=0.532, 3000/75²=0.533), φ(100)=0.30.
    let c0 = GbCoefficients { phi_form: 0.0, ..c };
    assert!((gb_phi(75.0, low, &c0) - 0.5322).abs() < 1e-3);
    assert!((gb_phi(100.0, low, &c0) - 0.30).abs() < 1e-9);
    // Table 5.1.5 kl presets and §5.1.3 notch areas.
    assert_eq!(GB_KL_PRESETS, [0.65, 0.8, 1.2, 1.0, 2.1, 2.4]);
    assert_eq!(gb_notch_a0_ratio(0, 0.8), 1.0);
    assert_eq!(gb_notch_a0_ratio(1, 0.8), 0.9);
    assert_eq!(gb_notch_a0_ratio(2, 0.8), 0.8);
    assert_eq!(gb_notch_a0_ratio(3, 0.8), 0.8);
}

#[test]
fn gb_column_hand_check() {
    // 200×200 TC13, l0 = 3.0 m: r = 57.74 mm, λ = 51.96 ≤ λc=91.45,
    // φ = 1/(1+51.96²/(1.43·π²·300)) = 0.6106 (2017 §5.1.4),
    // Ncap = φ·A·fc = 293.1 kN.
    let sec = rect(200.0, 200.0);
    let g = gb_grade("TC13").unwrap();
    let c = GbCoefficients::default();
    let f = MemberForces {
        n: -200e3,
        ..Default::default()
    };
    let res = gb_check_member(&sec, &par(3000.0, 3000.0), &f, g, &c);
    assert!((ratio(&res, "gb50005.buckling") - 200.0 / 293.10).abs() < 1e-3);
    assert!((ratio(&res, "gb50005.compression") - 200e3 / (40_000.0 * 12.0)).abs() < 1e-9);
    assert!((ratio(&res, "gb50005.slenderness") - 51.962 / 120.0).abs() < 1e-3);
}

#[test]
fn gb_beam_and_combined_hand_check() {
    // 150×300 TC13 beam, M = 20 kN·m, V = 15 kN, lb = 4.0 m:
    // σm = 8.889 MPa (ratio 0.684), τ = 0.500 MPa (ratio 0.333),
    // λB = 7.30, φl = 0.987.
    let sec = rect(150.0, 300.0);
    let g = gb_grade("TC13").unwrap();
    let c = GbCoefficients::default();
    let f = MemberForces {
        m_major: 20e6,
        v_major: 15e3,
        ..Default::default()
    };
    let res = gb_check_member(&sec, &par(4000.0, 4000.0), &f, g, &c);
    assert!((ratio(&res, "gb50005.bending") - 0.6838).abs() < 1e-3);
    assert!((ratio(&res, "gb50005.shear") - 0.3333).abs() < 1e-3);
    assert!((ratio(&res, "gb50005.ltb") - 0.6838 / 0.9867).abs() < 1e-3);
    // Combined: 200×200, N = −100 kN, M = 10 kN·m, l0 = 3 m.
    // Strength 0.843, stability (φm form, φ=0.6106) 1.116.
    let sec = rect(200.0, 200.0);
    let f = MemberForces {
        n: -100e3,
        m_major: 10e6,
        ..Default::default()
    };
    let res = gb_check_member(&sec, &par(3000.0, 3000.0), &f, g, &c);
    assert!((ratio(&res, "gb50005.combined_compression") - 0.8429).abs() < 1e-3);
    assert!((ratio(&res, "gb50005.combined_stability") - 1.1157).abs() < 1e-3);
    // Adjustment factors scale capacities.
    let c2 = GbCoefficients {
        adj_environment: 0.9,
        ..c
    };
    let res2 = gb_check_member(&sec, &par(3000.0, 3000.0), &f, g, &c2);
    assert!(
        ratio(&res2, "gb50005.combined_compression") > ratio(&res, "gb50005.combined_compression")
    );
}

#[test]
fn ec5_tables_kmod_kdef_kh() {
    let c24 = ec5_class("C24").unwrap();
    // EN 338:2016 values.
    assert_eq!(
        (c24.fm_k, c24.ft0_k, c24.fc0_k, c24.fv_k, c24.e0_05),
        (24.0, 14.5, 21.0, 4.0, 7_400.0)
    );
    assert_eq!(kmod_solid(1, LoadDuration::MediumTerm), 0.80);
    assert_eq!(kmod_solid(2, LoadDuration::Permanent), 0.60);
    assert_eq!(kmod_solid(3, LoadDuration::Instantaneous), 0.90);
    assert_eq!(kdef_solid(1), 0.6);
    assert_eq!(kdef_solid(2), 0.8);
    assert_eq!(kdef_solid(3), 2.0);
    let c = Ec5Coefficients::default();
    assert!((ec5_kh(100.0, &c) - 1.0845).abs() < 1e-3);
    assert_eq!(ec5_kh(300.0, &c), 1.0);
}

#[test]
fn ec5_column_and_beam_hand_check() {
    // C24 200×200 column, l0 = 3.0 m, kmod = 0.8, γM = 1.3:
    // λ = 51.96, λrel = 0.881, kc = 0.774, fc,0,d = 12.92 MPa,
    // Ncap = 400.3 kN.
    let sec = rect(200.0, 200.0);
    let class = ec5_class("C24").unwrap();
    let c = Ec5Coefficients::default();
    let f = MemberForces {
        n: -200e3,
        ..Default::default()
    };
    let res = ec5_check_member(&sec, &par(3000.0, 3000.0), &f, class, 0.8, &c);
    assert!((ratio(&res, "ec5.buckling") - 200.0 / 400.28).abs() < 1e-3);
    // Beam 150×300, M = 20 kN·m, V = 15 kN: fm,d = 14.77 MPa,
    // σm = 8.889 (0.602), τ = 0.746 with kcr (fv,d = 2.462, 0.303).
    let sec = rect(150.0, 300.0);
    let f = MemberForces {
        m_major: 20e6,
        v_major: 15e3,
        ..Default::default()
    };
    let res = ec5_check_member(&sec, &par(4000.0, 4000.0), &f, class, 0.8, &c);
    assert!((ratio(&res, "ec5.bending") - 0.6019).abs() < 1e-3);
    assert!((ratio(&res, "ec5.shear") - 0.3032).abs() < 1e-3);
    // Slender beam 100×300, lb = 8 m: σm,crit = 24.05 MPa,
    // λrel,m = 0.999, kcrit = 0.811.
    let sec = rect(100.0, 300.0);
    let (kcrit, lam_rel_m) = ec5_kcrit(&sec, 8000.0, class.fm_k, class.e0_05, &c);
    assert!((lam_rel_m - 0.999).abs() < 1e-2, "{lam_rel_m}");
    assert!((kcrit - 0.811).abs() < 1e-2, "{kcrit}");
    // kc boundary: stocky column kc = 1.
    let (kc, lam_rel) = ec5_kc(10.0, class.fc0_k, class.e0_05, c.beta_c);
    assert_eq!(kc, 1.0);
    assert!(lam_rel <= 0.3);
}

#[test]
fn ec5_combined_forms() {
    // Compression + bending: cross-section squared term (§6.2.4),
    // member linear kc term (§6.3.2) — member must govern here.
    let sec = rect(200.0, 200.0);
    let class = ec5_class("C24").unwrap();
    let c = Ec5Coefficients::default();
    let f = MemberForces {
        n: -100e3,
        m_major: 10e6,
        ..Default::default()
    };
    let res = ec5_check_member(&sec, &par(3000.0, 3000.0), &f, class, 0.8, &c);
    let cs = ratio(&res, "ec5.combined_section");
    let mem = ratio(&res, "ec5.combined_member");
    // σc = 2.5, fc,d = 12.92; σm = 7.5, fm,d = 14.77; kc = 0.774.
    let cs_exp = (2.5f64 / 12.923).powi(2) + 7.5 / 14.769;
    let mem_exp = 2.5 / (0.7744 * 12.923) + 7.5 / 14.769;
    assert!((cs - cs_exp).abs() < 1e-3, "{cs} vs {cs_exp}");
    assert!((mem - mem_exp).abs() < 1e-3, "{mem} vs {mem_exp}");
    assert!(mem > cs);
}
