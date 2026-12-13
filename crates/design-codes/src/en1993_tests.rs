use super::*;
use crate::steel_member::{PlateDims, plastic_moduli, torsion_estimate, warping_estimate};

fn approx(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

/// H400×200×8×13 plate section (mm), rolled.
fn h400() -> MemberSection {
    let dims = PlateDims {
        h: 400.0,
        b: 200.0,
        tw: 8.0,
        tf: 13.0,
    };
    let i_major = 229_648_682.7;
    let i_minor = 17_349_290.7;
    let (z_major, z_minor) = plastic_moduli(ShapeKind::I, &dims);
    MemberSection {
        kind: ShapeKind::I,
        dims,
        a: 8192.0,
        a_net: 8192.0,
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
        lcr_major: 3600.0,
        lcr_minor: 3600.0,
        lcr_lt: 3600.0,
        curve_major: BucklingCurve::A,
        curve_minor: BucklingCurve::B,
        c1: 1.0,
        cm_major: 0.9,
        cm_minor: 0.9,
        cm_lt: 0.9,
        class_override: None,
        flange_restrained: false,
    }
}

#[test]
fn grades_thickness_bands() {
    assert_eq!(grade("S355").unwrap().values(40.0), (355.0, 490.0));
    assert_eq!(grade("S355").unwrap().values(41.0), (335.0, 470.0));
    assert_eq!(grade("S235").unwrap().values(20.0).0, 235.0);
    assert_eq!(grade("S460").unwrap().values(80.0).0, 430.0);
    assert!(grade("Q355").is_none());
}

#[test]
fn chi_curves_a0_to_d() {
    let c = Coefficients::default();
    // χ at λ̄ = 0.5/1.0/1.5/2.0 for curves a0/a/b/c/d, independent
    // arithmetic from §6.3.1.2.
    let expect = [
        (0.5, [0.9513, 0.9243, 0.8842, 0.8430, 0.7793]),
        (1.0, [0.7253, 0.6656, 0.5970, 0.5399, 0.4671]),
        (1.5, [0.3953, 0.3724, 0.3422, 0.3145, 0.2766]),
        (2.0, [0.2323, 0.2229, 0.2095, 0.1962, 0.1766]),
    ];
    let curves = [
        BucklingCurve::A0,
        BucklingCurve::A,
        BucklingCurve::B,
        BucklingCurve::C,
        BucklingCurve::D,
    ];
    for (lam, row) in expect {
        for (k, curve) in curves.iter().enumerate() {
            approx(chi(lam, *curve, &c), row[k], 5e-4);
        }
    }
    approx(chi(0.2, BucklingCurve::D, &c), 1.0, 1e-12);
    approx(chi(0.0, BucklingCurve::D, &c), 1.0, 1e-12);
}

#[test]
fn bentley_pipe_example() {
    // Bentley STAAD.Pro EC3 verification example: CHS, A = 2670 mm²,
    // fy = 275 MPa, λ̄ = 1.834, curve a (α = 0.21) → χ = 0.2611,
    // Nb,Rd = 191.7 kN (γM1 = 1.0).
    let c = Coefficients::default();
    let chi_v = chi(1.834, BucklingCurve::A, &c);
    approx(chi_v, 0.2611, 5e-4);
    approx(chi_v * 2670.0 * 275.0 / 1000.0, 191.7, 0.3);
}

#[test]
fn classification_boundaries() {
    // S355: ε = 0.8136.  Flange outstand limits 9ε/10ε/14ε =
    // 7.32/8.14/11.39; web bending 72ε/83ε/124ε = 58.6/67.5/100.9;
    // web compression 33ε/38ε/42ε = 26.8/30.9/34.2.
    let sec = h400();
    // H400 flange c/t = 96/13 = 7.38 → Class 2; web c/t = 374/8 =
    // 46.75: bending Class 1, compression Class 4.
    let bend = classify(&sec, 355.0, 0.5, -1.0);
    assert_eq!(bend.flange_class, SectionClass::Class2);
    assert_eq!(bend.web_class, SectionClass::Class1);
    assert_eq!(bend.class, SectionClass::Class2);
    let comp = classify(&sec, 355.0, 1.0, 1.0);
    assert_eq!(comp.web_class, SectionClass::Class4);
    assert_eq!(comp.class, SectionClass::Class4);
    // Boundary: flange c/t exactly 9ε is Class 1.
    let mut s2 = h400();
    let eps = (235.0f64 / 355.0).sqrt();
    s2.dims.b = s2.dims.tw + 2.0 * 9.0 * eps * s2.dims.tf;
    assert_eq!(
        classify(&s2, 355.0, 0.5, -1.0).flange_class,
        SectionClass::Class1
    );
    s2.dims.b *= 1.01;
    assert_eq!(
        classify(&s2, 355.0, 0.5, -1.0).flange_class,
        SectionClass::Class2
    );
}

#[test]
fn hand_check_column_and_beam_ltb() {
    let c = Coefficients::default();
    let sec = h400();
    // Column S355, Lcr = 3.6 m both axes, curves a (y) / b (z):
    // λ̄y = 0.281 χy = 0.982; λ̄z = 1.024 χz = 0.582;
    // Nb,Rd = 1692.5 kN (z governs).
    let f = MemberForces {
        n: -1_000_000.0,
        ..Default::default()
    };
    let r = check_member(&sec, &params(), &f, 355.0, 490.0, None, &c);
    let bk = r.checks.iter().find(|x| x.kind == "ec3.buckling").unwrap();
    approx(bk.capacity / 1000.0, 1692.5, 1.0);
    // Beam I500×200×10×16 S355, L = 3.75 m, C1 = 1: Mcr = 873.5 kN·m,
    // λ̄LT = 0.923, χLT = 0.646 (curve b, h/b = 2.5 rolled → curve c?
    // h/b = 2.5 > 2 → curve c α = 0.49; hand value below uses the
    // module curve selection, recomputed in the verification note).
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
    approx(mcr(&beam, 3750.0, 1.0, &c) / 1e6, 873.5, 1.0);
    let lam_lt = (z_major * 355.0 / mcr(&beam, 3750.0, 1.0, &c)).sqrt();
    approx(lam_lt, 0.923, 0.002);
    approx(chi_lt(lam_lt, BucklingCurve::B, &c), 0.646, 0.002);
    assert_eq!(lt_curve(ShapeKind::I, true, 2.5), BucklingCurve::C);
    assert_eq!(lt_curve(ShapeKind::I, true, 1.5), BucklingCurve::B);
}

#[test]
fn annex_b_k_factors_and_cm() {
    // Class 2, susceptible, λy = 0.5, λz = 1.0, ny = nz = 0.3,
    // Cm = 0.9: kyy = 0.9(1+0.3·0.3) = 0.981 (cap 0.9·1.24);
    // kzz = 0.9(1+1.4·0.3) = 1.278 (cap equal); kyz = 0.6kzz;
    // kzy = 1 − 0.1·1.0/0.65·0.3 = 0.9538.
    let (kyy, kyz, kzy, kzz) = annex_b_k(
        SectionClass::Class2,
        true,
        0.5,
        1.0,
        0.3,
        0.3,
        0.9,
        0.9,
        0.9,
    );
    approx(kyy, 0.981, 1e-9);
    approx(kzz, 1.278, 1e-9);
    approx(kyz, 0.6 * 1.278, 1e-9);
    approx(kzy, 0.9538, 1e-4);
    approx(cm_from_end_moments(100.0, 100.0), 1.0, 1e-9);
    approx(cm_from_end_moments(100.0, -100.0), 0.4, 1e-9);
    approx(cm_from_end_moments(100.0, 0.0), 0.6, 1e-9);
}

#[test]
fn combined_member_and_cross_section() {
    let c = Coefficients::default();
    let sec = h400();
    let f = MemberForces {
        n: -800_000.0,
        m_major: 150e6,
        v_major: 100_000.0,
        ..Default::default()
    };
    let r = check_member(&sec, &params(), &f, 355.0, 490.0, None, &c);
    let kinds: Vec<&str> = r.checks.iter().map(|x| x.kind).collect();
    for k in [
        "ec3.compression_cross",
        "ec3.shear",
        "ec3.bending_major",
        "ec3.combined_cross",
        "ec3.buckling",
        "ec3.ltb",
        "ec3.combined_member",
    ] {
        assert!(kinds.contains(&k), "missing {k}: {kinds:?}");
    }
    // Shear: Av = max(A − 2btf + tw², η·hw·tw) = max(8192−5200+64,
    // 1.2·374·8) = max(3056, 3590) = 3590 mm²;
    // Vpl,Rd = 3590·355/√3 = 735.7 kN.
    let sh = r.checks.iter().find(|x| x.kind == "ec3.shear").unwrap();
    approx(sh.capacity / 1000.0, 735.7, 1.0);
}
