use super::*;

fn ratio(checks: &[MemberCheck], kind: &str) -> f64 {
    checks
        .iter()
        .find(|c| c.kind == kind)
        .unwrap_or_else(|| panic!("missing {kind}"))
        .ratio
}

#[test]
fn gb_fillet_weld_hand_check() {
    // hf = 6, side welds total 200 mm (lw = 188), Q345/E50 ffw = 200,
    // N = 100 kN, V = 50 kN: σf = 126.7, τf = 63.3,
    // sqrt((σf/1.22)² + τf²) = 121.6 MPa, ratio 0.608.
    let layout = ConnLayout {
        kind: ConnKind::FilletWeld,
        weld_size: 6.0,
        weld_len_side: 200.0,
        weld_len_front: 0.0,
        ..Default::default()
    };
    let f = ConnForces {
        n: 100e3,
        v: 50e3,
        m: 0.0,
    };
    let steel = gb_conn_steel("Q345").unwrap();
    let c = GbConnCoefficients::default();
    let (checks, warns) = gb_check_connection(&layout, &f, steel, "8.8", &c);
    assert!(warns.is_empty(), "{warns:?}");
    assert!((ratio(&checks, "gb.conn.fillet") - 0.6080).abs() < 1e-3);
    // Long side weld: lw = 500 > 60hf = 360 → αf = 1.5 − 488/720 = 0.822.
    let layout2 = ConnLayout {
        weld_len_side: 500.0,
        ..layout
    };
    let (checks2, _) = gb_check_connection(&layout2, &f, steel, "8.8", &c);
    let alpha = checks2[0]
        .detail
        .iter()
        .find(|d| d.0 == "αf")
        .map(|d| d.1)
        .unwrap();
    assert!((alpha - 0.8222).abs() < 1e-3, "{alpha}");
    // Below-minimum weld warns.
    let layout3 = ConnLayout {
        weld_len_side: 30.0,
        ..layout
    };
    let (_, warns3) = gb_check_connection(&layout3, &f, steel, "8.8", &c);
    assert!(warns3.iter().any(|w| w.contains("minimum")));
}

#[test]
fn gb_ordinary_and_friction_bolts_hand_check() {
    // 4×M20 grade 4.6, single shear, bearing t = 10 Q345:
    // Nvb = 44.0 kN, Ncb = 77.0 kN, Ntb = 41.7 kN.
    // V = 100 kN, Nt = 40 kN total: shear ratio 0.568, combined 0.617.
    let layout = ConnLayout {
        kind: ConnKind::OrdinaryBolts,
        bolt_d: 20.0,
        bolt_count: 4,
        shear_planes: 1.0,
        bearing_t: 10.0,
        ..Default::default()
    };
    let f = ConnForces {
        n: 40e3,
        v: 100e3,
        m: 0.0,
    };
    let steel = gb_conn_steel("Q345").unwrap();
    let c = GbConnCoefficients::default();
    let (checks, _) = gb_check_connection(&layout, &f, steel, "4.6", &c);
    assert!((ratio(&checks, "gb.conn.bolt_shear") - 0.5684).abs() < 1e-3);
    assert!((ratio(&checks, "gb.conn.bolt_combined") - 0.6170).abs() < 1e-3);
    // Friction: 4×M20 10.9, P = 155 kN, μ = 0.45, nf = 1:
    // Nvb = 62.8 kN, Ntb = 124 kN, combined 0.479.
    assert_eq!(gb_pretension_kn("10.9", 20.0), Some(155.0));
    assert_eq!(gb_pretension_kn("8.8", 24.0), Some(175.0));
    assert_eq!(gb_pretension_kn("10.9", 18.0), None);
    let layout = ConnLayout {
        kind: ConnKind::FrictionBolts,
        ..layout
    };
    let (checks, _) = gb_check_connection(&layout, &f, steel, "10.9", &c);
    assert!((ratio(&checks, "gb.conn.friction_combined") - 0.4789).abs() < 1e-3);
    assert!((ratio(&checks, "gb.conn.friction_slip") - 25.0 / 62.775).abs() < 1e-3);
}

#[test]
fn gb_butt_weld_check() {
    // t = 10, length 210 → lw = 190, area 1900 mm², Q345 ftw = 310.
    // N = 300 kN: σ = 157.9 MPa; V = 100 kN: τ = 78.9 MPa;
    // von Mises sqrt(σ²+3τ²) = 208.9 vs 1.1·310 = 341 → 0.613.
    let layout = ConnLayout {
        kind: ConnKind::ButtWeld,
        butt_t: 10.0,
        butt_len: 210.0,
        ..Default::default()
    };
    let f = ConnForces {
        n: 300e3,
        v: 100e3,
        m: 0.0,
    };
    let steel = gb_conn_steel("Q345").unwrap();
    let c = GbConnCoefficients::default();
    let (checks, _) = gb_check_connection(&layout, &f, steel, "8.8", &c);
    assert!((ratio(&checks, "gb.conn.butt") - 0.6126).abs() < 2e-3);
    assert!((ratio(&checks, "gb.conn.butt_shear") - 78.95 / 180.0).abs() < 1e-3);
}

#[test]
fn aisc_fillet_and_bolts_hand_check() {
    // E70 fillet hf = 6, length 200: Rn = 245.4 kN, φRn = 184.0 kN;
    // demand sqrt(100² + 50²) = 111.8 kN, ratio 0.608 (LRFD).
    let layout = ConnLayout {
        kind: ConnKind::FilletWeld,
        weld_size: 6.0,
        weld_len_side: 200.0,
        weld_len_front: 0.0,
        ..Default::default()
    };
    let f = ConnForces {
        n: 100e3,
        v: 50e3,
        m: 0.0,
    };
    let c = AiscConnCoefficients::default();
    let (checks, _) =
        aisc_check_connection(&layout, &f, "Group 120 (A325)", false, 450.0, true, &c);
    assert!((ratio(&checks, "aisc.conn.fillet") - 0.6076).abs() < 1e-3);
    // ASD: capacity Rn/Ω = 122.7 kN, ratio 0.911.
    let (checks, _) =
        aisc_check_connection(&layout, &f, "Group 120 (A325)", false, 450.0, false, &c);
    assert!((ratio(&checks, "aisc.conn.fillet") - 111.80 / 122.68).abs() < 1e-3);
    // Bolts 4×M20 Group 120, threads included, Fu = 470, t = 10,
    // lc = 30: Rn,shear = 116.2 kN (φ 87.2), Rn,bearing = 169.2 kN.
    let layout = ConnLayout {
        kind: ConnKind::OrdinaryBolts,
        bolt_d: 20.0,
        bolt_count: 4,
        shear_planes: 1.0,
        bearing_t: 10.0,
        clear_dist: 30.0,
        ..Default::default()
    };
    let (checks, _) =
        aisc_check_connection(&layout, &f, "Group 120 (A325)", false, 470.0, true, &c);
    assert!((ratio(&checks, "aisc.conn.bolt_shear") - 12.5 / 87.18).abs() < 1e-3);
    assert!((ratio(&checks, "aisc.conn.bolt_bearing") - 12.5 / (0.75 * 169.2)).abs() < 1e-3);
    // Combined J3.7 with small shear: F'nt capped at Fnt = 620.
    assert!((ratio(&checks, "aisc.conn.bolt_combined") - 25.0 / 146.08).abs() < 1e-3);
    // Threads excluded raises shear capacity (Fnv 470 vs 370).
    let (checks_x, _) =
        aisc_check_connection(&layout, &f, "Group 120 (A325)", true, 470.0, true, &c);
    assert!(ratio(&checks_x, "aisc.conn.bolt_shear") < ratio(&checks, "aisc.conn.bolt_shear"));
}
