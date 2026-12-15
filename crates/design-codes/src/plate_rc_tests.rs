use super::*;

fn mat() -> Materials {
    // C30 / HRB400.
    Materials {
        fcu_k: 30.0,
        fc: 14.3,
        ft: 1.43,
        ftk: 2.01,
        ec: 30_000.0,
        fy: 360.0,
        fy_c: 360.0,
        fyv: 270.0,
        es: 200_000.0,
        plain_bar: false,
    }
}

fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} (tol {tol})");
}

#[test]
fn wood_armer_arithmetic() {
    // Sagging both ways with torsion: bottom adds |Mxy|, top nil.
    let d = wood_armer(30.0, 20.0, 10.0);
    close(d.bot_x, 40.0, 1e-12);
    close(d.bot_y, 30.0, 1e-12);
    close(d.top_x, 0.0, 1e-12);
    close(d.top_y, 0.0, 1e-12);
    // Hogging x, sagging y: correction terms mxy²/|m|.
    let d = wood_armer(-30.0, 20.0, 10.0);
    close(d.bot_x, 0.0, 1e-12);
    close(d.bot_y, 20.0 + 100.0 / 30.0, 1e-12);
    close(d.top_x, 30.0 + 100.0 / 20.0, 1e-12);
    close(d.top_y, 0.0, 1e-12);
    // Pure torsion: both faces, both directions.
    let d = wood_armer(0.0, 0.0, -15.0);
    close(d.bot_x, 15.0, 1e-12);
    close(d.bot_y, 15.0, 1e-12);
    close(d.top_x, 15.0, 1e-12);
    close(d.top_y, 15.0, 1e-12);
    // One direction strongly hogging.
    let d = wood_armer(10.0, -40.0, 5.0);
    close(d.bot_x, 10.0 + 25.0 / 40.0, 1e-12);
    close(d.bot_y, 0.0, 1e-12);
    close(d.top_x, 0.0, 1e-12);
    close(d.top_y, 40.0 + 25.0 / 10.0, 1e-12);
    // No torsion: plain sagging/hogging split.
    let d = wood_armer(25.0, -12.0, 0.0);
    close(d.bot_x, 25.0, 1e-12);
    close(d.bot_y, 0.0, 1e-12);
    close(d.top_x, 0.0, 1e-12);
    close(d.top_y, 12.0, 1e-12);
}

#[test]
fn required_as_and_capacity_hand_check() {
    let m = mat();
    let coef = Coefficients::default();
    // h = 200, a_s = 25, h0 = 175, m = 30 kN·m/m.
    let (as_req, xi, insuff) = required_as(30_000.0, 200.0, 25.0, &m, &coef);
    let alpha_s: f64 = 30e6 / (14.3 * 1000.0 * 175.0 * 175.0);
    let xi_exp = 1.0 - (1.0 - 2.0 * alpha_s).sqrt();
    close(xi, xi_exp, 1e-12);
    close(as_req, 14.3 * 1000.0 * xi_exp * 175.0 / 360.0, 0.01);
    assert!(!insuff);
    // Capacity with that As returns the moment.
    close(
        moment_capacity_per_m(as_req, 200.0, 25.0, &m),
        30_000.0,
        1e-3,
    );
    // Minimum reinforcement governs at tiny moments:
    // max(0.002, 0.45·1.43/360)·1000·200 = 400 mm²/m.
    let (as_min, _, _) = required_as(1_000.0, 200.0, 25.0, &m, &coef);
    close(as_min, 400.0, 1e-9);
    // Over-reinforced demand flags insufficient.
    let (_, _, insuff) = required_as(300_000.0, 200.0, 25.0, &m, &coef);
    assert!(insuff);
}

#[test]
fn crack_width_hand_check() {
    let m = mat();
    let coef = Coefficients::default();
    let par = PlateParams {
        thickness: 200.0,
        a_s_bot: 25.0,
        a_s_top: 25.0,
        cover_bot: 20.0,
        cover_top: 20.0,
        bar_dia: 12.0,
        asx_bot: 600.0,
        asy_bot: 600.0,
        asx_top: 600.0,
        asy_top: 600.0,
    };
    // mq = 20 kN·m/m, As = 600: σs = 20e6/(0.87·175·600).
    let sigma: f64 = 20e6 / (0.87 * 175.0 * 600.0);
    // ρte = 600/(0.5·1000·200) = 0.006 → floored to 0.01.
    let psi = (1.1 - 0.65 * 2.01 / (0.01 * sigma)).clamp(0.2, 1.0);
    let w_exp = 1.9 * psi * sigma / 200_000.0 * (1.9 * 20.0 + 0.08 * 12.0 / 0.01);
    close(
        crack_width(20_000.0, 600.0, &par, false, &m, &coef),
        w_exp,
        1e-9,
    );
    assert!(w_exp > 0.1 && w_exp < 0.2, "w = {w_exp}");
}

#[test]
fn punching_hand_check() {
    let m = mat();
    let coef = Coefficients::default();
    // Interior 400×400 column, h = 250, h0 = 210.
    close(
        critical_perimeter(400.0, 400.0, 210.0, ColumnPosition::Interior),
        2440.0,
        1e-12,
    );
    close(
        critical_perimeter(400.0, 400.0, 210.0, ColumnPosition::Edge),
        1620.0,
        1e-12,
    );
    close(
        critical_perimeter(400.0, 400.0, 210.0, ColumnPosition::Corner),
        1010.0,
        1e-12,
    );
    let i = PunchingInput {
        cx: 400.0,
        cy: 400.0,
        thickness: 250.0,
        h0: 210.0,
        position: ColumnPosition::Interior,
        fl: 600e3,
        moment: 0.0,
        asv: 0.0,
    };
    let r = punching(&i, &m, &coef);
    // η = min(0.4+1.2/1, 0.5+40·210/(4·2440)) = min(1.6, 1.361).
    let eta = 0.5 + 40.0 * 210.0 / (4.0 * 2440.0);
    close(r.eta, eta, 1e-12);
    close(r.beta_h, 1.0, 1e-12);
    close(r.capacity, 0.7 * 1.43 * eta * 2440.0 * 210.0, 1.0);
    close(r.ratio, 600e3 / r.capacity, 1e-12);
    assert!(r.ratio < 1.0, "{r:?}");
    // Stirrups add 0.8·fyv·Asv, capped by 1.05·βh·ft·η·um·h0.
    let i2 = PunchingInput {
        asv: 1000.0,
        fl: 900e3,
        ..i
    };
    let r2 = punching(&i2, &m, &coef);
    close(
        r2.capacity_with_stirrups,
        (r.capacity + 0.8 * 270.0 * 1000.0).min(1.05 * 1.43 * eta * 2440.0 * 210.0),
        1.0,
    );
    // Thick slab βh interpolation at h = 1400: 1.0 − 0.5·0.1.
    let i3 = PunchingInput {
        thickness: 1400.0,
        ..i
    };
    close(punching(&i3, &m, &coef).beta_h, 0.95, 1e-12);
}

#[test]
fn plate_point_and_wall_strip() {
    let m = mat();
    let coef = Coefficients::default();
    let par = PlateParams {
        thickness: 200.0,
        a_s_bot: 25.0,
        a_s_top: 25.0,
        cover_bot: 20.0,
        cover_top: 20.0,
        bar_dia: 12.0,
        asx_bot: 800.0,
        asy_bot: 800.0,
        asx_top: 800.0,
        asy_top: 800.0,
    };
    let f = ShellForces {
        mx: 30_000.0,
        my: 20_000.0,
        mxy: 10_000.0,
        nx: 100.0, // 100 N/mm tension → +100·1000/360/2 per face
        ..Default::default()
    };
    let q = ShellForces {
        mx: 18_000.0,
        my: 12_000.0,
        mxy: 6_000.0,
        ..Default::default()
    };
    let res = check_plate_point(&par, &m, &f, Some(&q), &coef);
    // bot_x design moment 40 kN·m/m.
    close(res.design_moments.bot_x, 40_000.0, 1e-9);
    let (as40, _, _) = required_as(40_000.0, 200.0, 25.0, &m, &coef);
    close(
        res.required.asx_bot,
        as40 + 100.0 * 1000.0 / 360.0 / 2.0,
        0.01,
    );
    assert!(res.checks.iter().all(|c| c.ratio.is_finite()));
    assert!(res.checks.iter().any(|c| c.kind == CheckKind::PlateCrack));
    // Wall strip 1000×200, N = −800 kN, M = 40 kN·m, l0 = 3 m.
    let w = wall_strip(
        &WallStripInput {
            strip_width: 1000.0,
            thickness: 200.0,
            l0: 3000.0,
            as_face: 1000.0,
            a_s: 25.0,
            n: -800e3,
            m: 40e6,
            design_mode: true,
        },
        &m,
        &coef,
    );
    // φ at l0/i = 3000/(200/√12) = 51.96: table interp 48→0.92, 55→0.87.
    let lam = 3000.0 / (200.0 / 12f64.sqrt());
    close(w.phi, 0.92 - (lam - 48.0) / 7.0 * 0.05, 1e-9);
    assert!(
        w.ratio.is_finite() && w.ratio > 0.0 && w.ratio < 1.5,
        "{w:?}"
    );
    assert!(w.as_required_face >= 0.0);
}

#[test]
fn provenance_all_partial() {
    let prov = Coefficients::provenance();
    assert_eq!(prov.len(), 24);
    assert!(prov.iter().all(|q| q.status == VerificationStatus::Partial));
    let mut keys: Vec<_> = prov.iter().map(|q| q.key).collect();
    keys.sort_unstable();
    keys.dedup();
    assert_eq!(keys.len(), prov.len());
}
