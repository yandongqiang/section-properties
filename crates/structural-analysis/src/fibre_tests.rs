//! F2 fibre/hysteresis tests, including analytical benchmarks:
//! RC rectangular section yield/ultimate moment vs independent
//! numerical integration of the stress block, bilinear hysteresis
//! energy vs the closed form, fibre element elastic stiffness vs
//! the Euler–Bernoulli matrix.

use super::*;

fn rc_section() -> FibreSection {
    // b (width z) = 0.30, h (depth y) = 0.60, cover 0.04,
    // 3x20mm top+bottom, fck 30 MPa, fy 400 MPa, no hardening.
    let g = FibreGeometry {
        grid_y: 60,
        grid_z: 6,
        ..Default::default()
    };
    let steel = SteelParams {
        hardening_ratio: 0.0,
        ..Default::default()
    };
    generate_section(&g, ConcreteParams::default(), steel).unwrap()
}

/// Independent hand calculation: integrate the concrete backbone
/// over the depth with a linear strain profile (Simpson, 20001
/// slices) + discrete rebar, solving eps0 for N = 0 at a given
/// extreme compressive strain / curvature state.  Returns moment.
fn hand_eval(eps0: f64, phi: f64) -> (f64, f64) {
    let (b, h, cover) = (0.30, 0.60, 0.04);
    let conc = ConcreteParams::default();
    let steel = SteelParams {
        hardening_ratio: 0.0,
        ..Default::default()
    };
    let ab = 3.0 * std::f64::consts::PI * 0.02f64.powi(2) / 4.0;
    let n = 20000usize;
    let (mut nn, mut mm) = (0.0, 0.0);
    for i in 0..=n {
        let y = -h / 2.0 + h * i as f64 / n as f64;
        let (sig, _) = conc.backbone(eps0 - y * phi);
        let w = if i == 0 || i == n {
            1.0
        } else if i % 2 == 1 {
            4.0
        } else {
            2.0
        };
        nn += w * sig * b;
        mm += w * (-y) * sig * b;
    }
    nn *= h / (3.0 * n as f64);
    mm *= h / (3.0 * n as f64);
    for &yy in &[h / 2.0 - cover, -h / 2.0 + cover] {
        let eps = eps0 - yy * phi;
        let sig = (steel.es * eps).clamp(-steel.fy, steel.fy);
        nn += ab * sig;
        mm += -yy * ab * sig;
    }
    (nn, mm)
}

fn hand_moment(phi: f64, eps_top: Option<f64>) -> f64 {
    let (b, h, cover) = (0.30, 0.60, 0.04);
    let conc = ConcreteParams::default();
    let steel = SteelParams {
        hardening_ratio: 0.0,
        ..Default::default()
    };
    let ab = 3.0 * std::f64::consts::PI * 0.02f64.powi(2) / 4.0;
    let eval = |eps0: f64| -> (f64, f64) {
        // eps(y) = eps0 - y*phi; M = int -y*sigma*b dy + rebar.
        let n = 20000usize;
        let (mut nn, mut mm) = (0.0, 0.0);
        for i in 0..=n {
            let y = -h / 2.0 + h * i as f64 / n as f64;
            let (sig, _) = conc.backbone(eps0 - y * phi);
            let w = if i == 0 || i == n {
                1.0
            } else if i % 2 == 1 {
                4.0
            } else {
                2.0
            };
            nn += w * sig * b;
            mm += w * (-y) * sig * b;
        }
        nn *= h / (3.0 * n as f64);
        mm *= h / (3.0 * n as f64);
        for &yy in &[h / 2.0 - cover, -h / 2.0 + cover] {
            let eps = eps0 - yy * phi;
            let sig = (steel.es * eps).clamp(-steel.fy, steel.fy);
            nn += ab * sig;
            mm += -yy * ab * sig;
        }
        (nn, mm)
    };
    let eps0 = match eps_top {
        // Extreme compression fibre (y = +h/2) at -eps_top.
        Some(et) => -et + (h / 2.0) * phi,
        None => {
            let (mut lo, mut hi) = (-0.02, 0.02);
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                if eval(mid).0 > 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            0.5 * (lo + hi)
        }
    };
    eval(eps0).1
}

#[test]
fn concrete_backbone_points() {
    let p = ConcreteParams::default();
    let (s, _) = p.backbone(-p.eps_c0);
    assert!((s + p.fck).abs() < 1.0, "peak {s}");
    let (s, _) = p.backbone(-p.eps_cu);
    assert!((s + p.residual_ratio * p.fck).abs() < 1.0, "residual {s}");
    let (s, t) = p.backbone(0.0);
    assert_eq!((s, t), (0.0, 2.0 * p.fck / p.eps_c0));
    // Confinement raises peak and peak strain (Mander-lite).
    let pc = ConcreteParams {
        confinement: 1.3,
        ..p
    };
    assert!((pc.fcc() - 1.3 * p.fck).abs() < 1.0);
    assert!(pc.eps_cc() > p.eps_c0 && pc.eps_cu_eff() > p.eps_cu);
    assert!(ConcreteParams { fck: -1.0, ..p }.validate().is_err());
}

#[test]
fn steel_bilinear_cyclic() {
    let p = SteelParams {
        hardening_ratio: 0.0,
        ..Default::default()
    };
    let m = FibreMaterial::Steel(p);
    let st = MaterialState::default();
    let (s, _, st) = material_eval(&m, &st, 0.004);
    assert!((s - p.fy).abs() < 1.0);
    // Unload elastically to zero stress at eps = eps_p = 0.002.
    let (s, t, st) = material_eval(&m, &st, 0.002);
    assert!(s.abs() < 1.0 && (t - p.es).abs() < 1.0);
    // Reverse yield at -fy after 2*eps_y of elastic range.
    let (s, _, _) = material_eval(&m, &st, -0.002);
    assert!((s + p.fy).abs() < 1.0, "reverse {s}");
}

#[test]
fn steel_menegotto_pinto_rounded() {
    let p = SteelParams {
        model: SteelModel::MenegottoPinto,
        hardening_ratio: 0.01,
        ..Default::default()
    };
    let m = FibreMaterial::Steel(p);
    let mut st = MaterialState::default();
    // Monotonic: at eps_y stress below fy (rounded knee), at
    // 5*eps_y close to the hardening asymptote.
    let (s1, _, st1) = material_eval(&m, &st, p.eps_y());
    assert!(s1 < p.fy && s1 > 0.85 * p.fy, "knee {s1}");
    let (s5, _, _) = material_eval(&m, &st1, 5.0 * p.eps_y());
    let asym = p.fy + 0.01 * p.es * 4.0 * p.eps_y();
    assert!((s5 - asym).abs() / asym < 0.03, "asym {s5} vs {asym}");
    // Cyclic: bounded, sign-correct.
    st = st1;
    for &eps in &[0.01, -0.01, 0.01, -0.01, 0.0] {
        let (s, t, ns) = material_eval(&m, &st, eps);
        st = ns;
        assert!(s.abs() < 1.3 * p.fy && t > 0.0, "eps {eps} sig {s} tan {t}");
    }
}

#[test]
fn section_elastic_properties() {
    // Plain concrete rectangle: EA / EIz from the parabola tangent.
    let g = FibreGeometry {
        bar_dia: 0.0,
        grid_y: 40,
        grid_z: 20,
        ..Default::default()
    };
    let sec = generate_section(&g, ConcreteParams::default(), SteelParams::default()).unwrap();
    let (a, yb, zb, iy, iz) = sec.geometry();
    assert!((a - 0.18).abs() < 1e-9 && yb.abs() < 1e-12 && zb.abs() < 1e-12);
    assert!(
        (iz - 0.3 * 0.6f64.powi(3) / 12.0).abs() / iz < 0.01,
        "Iz {iz}"
    );
    assert!(
        (iy - 0.6 * 0.3f64.powi(3) / 12.0).abs() / iy < 0.01,
        "Iy {iy}"
    );
    let ev = sec.eval([0.0, 0.0, 0.0], &sec.virgin_states());
    let e0 = 2.0 * 30.0e6 / 0.002;
    assert!((ev.tangent[0][0] - e0 * a).abs() / (e0 * a) < 1e-9);
    assert!((ev.tangent[2][2] - e0 * iz).abs() / (e0 * iz) < 0.01);
    assert!(ev.tangent[0][2].abs() < 1.0);
}

#[test]
fn generators_all_shapes() {
    for shape in [
        FibreShape::RcRectangle,
        FibreShape::RcCircle,
        FibreShape::SteelI,
        FibreShape::SteelBox,
        FibreShape::SteelTube,
    ] {
        let g = FibreGeometry {
            shape,
            ..Default::default()
        };
        let sec = generate_section(&g, ConcreteParams::default(), SteelParams::default())
            .unwrap_or_else(|e| panic!("{shape:?}: {e}"));
        assert!(
            sec.fibres.len() > 10,
            "{shape:?} fibres {}",
            sec.fibres.len()
        );
        let (a, yb, zb, _, _) = sec.geometry();
        assert!(
            a > 0.0 && yb.abs() < 0.02 && zb.abs() < 0.02,
            "{shape:?} centroid"
        );
    }
    // Steel I area vs hand: 2*0.3*0.016 + (0.6-0.032)*0.01.
    let g = FibreGeometry {
        shape: FibreShape::SteelI,
        ..Default::default()
    };
    let sec = generate_section(&g, ConcreteParams::default(), SteelParams::default()).unwrap();
    let expect = 2.0 * 0.3 * 0.016 + (0.6 - 0.032) * 0.01;
    assert!((sec.geometry().0 - expect).abs() / expect < 0.02);
}

#[test]
fn mphi_rc_benchmark() {
    let sec = rc_section();
    let curve = moment_curvature(&sec, 2, 0.0, 0.12, 600).unwrap();
    let [phi_y, m_y] = curve.yield_point.expect("yield reached");
    let [phi_u, m_u] = curve.ultimate_point.expect("ultimate");
    let [_, m_peak] = curve.peak_point.expect("peak");
    // Hand yield moment: curvature where tension steel reaches eps_y.
    // Solve phi by bisection on the hand model strain state:
    // eps_steel_t = eps0 + (h/2-cover)*phi with N=0 — approximate by
    // scanning hand_moment's eps0 solution indirectly: use the fibre
    // phi_y and compare moments at the same curvature (the stress
    // block integration is the independent part).
    let m_y_hand = hand_moment(phi_y, None);
    // Ultimate hand calc: strain profile with extreme compression
    // at eps_cu and N = 0 (virgin backbone integration); solve phi.
    let (mut lo, mut hi) = (0.001, 0.3);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        let eps0 = -0.0035 + 0.3 * mid;
        if hand_eval(eps0, mid).0 > 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let phi_u_hand = 0.5 * (lo + hi);
    let m_u_hand = hand_eval(-0.0035 + 0.3 * phi_u_hand, phi_u_hand).1;
    // Same profile through the fibre section (virgin states).
    let ev_u = sec.eval(
        [-0.0035 + 0.3 * phi_u_hand, 0.0, phi_u_hand],
        &sec.virgin_states(),
    );
    assert!(
        (ev_u.forces[2] - m_u_hand).abs() / m_u_hand < 0.02,
        "virgin ultimate profile: fibre {} vs hand {m_u_hand}",
        ev_u.forces[2]
    );
    assert!(
        (phi_u - phi_u_hand).abs() / phi_u_hand < 0.15,
        "phi_u {phi_u} vs hand {phi_u_hand} (path effect: cracked fibres reload on the secant)"
    );
    eprintln!(
        "M-phi benchmark: phi_y={phi_y:.5} M_y={:.1} kNm hand={:.1}; phi_u={phi_u:.5} M_u={:.1} hand={:.1}; peak={:.1}",
        m_y / 1000.0,
        m_y_hand / 1000.0,
        m_u / 1000.0,
        m_u_hand / 1000.0,
        m_peak / 1000.0
    );
    assert!(
        (m_y - m_y_hand).abs() / m_y_hand < 0.02,
        "M_y {m_y} vs hand {m_y_hand}"
    );
    // M-phi ultimate vs virgin-profile hand value: the sweep is
    // path-dependent (cracked fibres reload on the secant line),
    // so a wider tolerance applies.
    assert!(
        (m_u - m_u_hand).abs() / m_u_hand < 0.05,
        "M_u {m_u} vs hand {m_u_hand}"
    );
    // Sanity magnitudes: My ~ 190 kNm, Mu ~ 210 kNm for this section.
    assert!(m_y > 150.0e3 && m_y < 230.0e3, "M_y {m_y}");
    assert!(m_peak >= m_u * 0.99 && m_peak > m_y);
    assert!(phi_u > phi_y);
    // Axial target honoured along the curve.
    assert!(curve.points.iter().all(|p| p.axial.abs() < 5000.0));
}

#[test]
fn mphi_axial_load_effect() {
    let sec = rc_section();
    let m0 = moment_curvature(&sec, 2, 0.0, 0.02, 100)
        .unwrap()
        .peak_point
        .unwrap()[1];
    let mc = moment_curvature(&sec, 2, -1.0e6, 0.02, 100)
        .unwrap()
        .peak_point
        .unwrap()[1];
    // Moderate compression raises moment capacity.
    assert!(mc > m0, "M(N=-1MN) {mc} vs M(0) {m0}");
}

#[test]
fn pm_benchmark() {
    let sec = rc_section();
    let pm = pm_interaction(&sec, 2, 60).unwrap();
    // Pure compression hand: fck*A_c + fy*A_s (at eps_c0 steel is at
    // yield: eps_c0 = eps_y = 0.002).
    let a_c = 0.18;
    let a_s = 6.0 * std::f64::consts::PI * 0.02f64.powi(2) / 4.0;
    let n0_hand = -(30.0e6 * a_c + 400.0e6 * a_s);
    eprintln!(
        "P-M benchmark: N0={:.0} kN hand={:.0}; Nt={:.0} kN; balanced N={:.0} kN M={:.1} kNm",
        pm.n_compression / 1000.0,
        n0_hand / 1000.0,
        pm.n_tension / 1000.0,
        pm.balanced.unwrap()[0] / 1000.0,
        pm.balanced.unwrap()[1] / 1000.0
    );
    assert!(
        (pm.n_compression - n0_hand).abs() / n0_hand.abs() < 0.02,
        "N0 {} vs hand {n0_hand}",
        pm.n_compression
    );
    // Pure tension: steel only.
    let nt_hand = 400.0e6 * a_s;
    assert!((pm.n_tension - nt_hand).abs() / nt_hand < 0.02);
    let bal = pm.balanced.expect("balanced");
    // Balanced axial between pure tension and pure compression,
    // compression side, moment above the N=0 moment.
    assert!(bal[0] < 0.0 && bal[0] > pm.n_compression);
    let m0 = moment_curvature(&sec, 2, 0.0, 0.03, 200)
        .unwrap()
        .peak_point
        .unwrap()[1];
    assert!(bal[1] > m0, "balanced M {} vs M0 {m0}", bal[1]);
    // Hand balanced depth: c_b = eps_cu/(eps_cu+eps_y)*d_eff.
    let c_b = 0.0035 / (0.0035 + 0.002) * (0.6 - 0.04);
    assert!(c_b > 0.3 && c_b < 0.4);
}

#[test]
fn gauss_lobatto_weights() {
    for n in 2..=8 {
        let gl = gauss_lobatto(n);
        let sum: f64 = gl.iter().map(|(_, w)| w).sum();
        assert!((sum - 2.0).abs() < 1e-12, "n={n} sum {sum}");
        assert!((gl[0].0 + 1.0).abs() < 1e-12 && (gl[n - 1].0 - 1.0).abs() < 1e-12);
        // Exact for x^(2n-3).
        let deg = 2 * n - 3;
        let num: f64 = gl.iter().map(|(x, w)| w * x.powi(deg as i32)).sum();
        let exact = if deg % 2 == 1 {
            0.0
        } else {
            2.0 / (deg + 1) as f64
        };
        assert!(
            (num - exact).abs() < 1e-10,
            "n={n} deg {deg}: {num} vs {exact}"
        );
    }
}

#[test]
fn fibre_element_elastic_stiffness() {
    // All-steel rectangle: element tangent = EB axial+bending matrix.
    let g = FibreGeometry {
        shape: FibreShape::SteelBox,
        depth: 0.4,
        width: 0.2,
        flange_t: 0.02,
        web_t: 0.02,
        grid_y: 20,
        grid_z: 10,
        ..Default::default()
    };
    let sec = generate_section(&g, ConcreteParams::default(), SteelParams::default()).unwrap();
    let (a, _, _, iy, iz) = sec.geometry();
    let (e, l) = (200.0e9, 3.0);
    let ev = fibre_element_eval(&sec, l, 5, &[0.0; 12], &[]);
    let k = &ev.tangent;
    let checks = [
        (k[0][0], e * a / l, "axial"),
        (k[1][1], 12.0 * e * iz / l.powi(3), "kz shear"),
        (k[5][5], 4.0 * e * iz / l, "kz rot"),
        (k[5][11], 2.0 * e * iz / l, "kz coupling"),
        (k[2][2], 12.0 * e * iy / l.powi(3), "ky shear"),
        (k[4][4], 4.0 * e * iy / l, "ky rot"),
        (k[4][10], 2.0 * e * iy / l, "ky coupling"),
        (k[1][5], 6.0 * e * iz / l.powi(2), "kz v-theta"),
        (k[2][4], -6.0 * e * iy / l.powi(2), "ky w-theta"),
    ];
    for (got, expect, label) in checks {
        assert!(
            (got - expect).abs() / expect.abs() < 0.01,
            "{label}: {got} vs {expect}"
        );
    }
}

#[test]
fn hysteresis_bilinear_energy_benchmark() {
    // My=100 kNm, theta_y=0.005, Mu=110 at theta_u=0.02 =>
    // hardening slope = 10k/0.015, b = hard/kh.
    let bb = HingeBackbone::new(100.0e3, 110.0e3, 0.005, 0.02);
    let kh = bb.elastic_stiffness();
    let b = bb.hardening() / kh;
    let amp = 4.0 * bb.theta_y;
    let params = HysteresisParams {
        model: HysteresisModel::BilinearKinematic,
        ..Default::default()
    };
    let (_, e_cycle) = hysteresis_loop(&bb, &params, amp, 3, 200);
    // Closed form for bilinear kinematic loop area.
    let e_hand = 4.0 * (1.0 - b) * bb.my * (amp - bb.theta_y);
    eprintln!("bilinear hysteresis: E_cycle={e_cycle:.1} J hand={e_hand:.1} J b={b:.4}");
    assert!(
        (e_cycle - e_hand).abs() / e_hand < 0.02,
        "E {e_cycle} vs hand {e_hand}"
    );
}

#[test]
fn hysteresis_clough_takeda_dissipate_less() {
    let bb = HingeBackbone::new(100.0e3, 110.0e3, 0.005, 0.02);
    let amp = 4.0 * bb.theta_y;
    let energies: Vec<f64> = [
        HysteresisModel::Backbone,
        HysteresisModel::BilinearKinematic,
        HysteresisModel::Clough,
        HysteresisModel::Takeda,
    ]
    .iter()
    .map(|&model| {
        let params = HysteresisParams {
            model,
            ..Default::default()
        };
        hysteresis_loop(&bb, &params, amp, 3, 200).1
    })
    .collect();
    eprintln!("hysteresis energies backbone/bilinear/clough/takeda: {energies:?}");
    assert_eq!(energies[0], 0.0);
    assert!(
        energies[2] > 0.0 && energies[2] < energies[1],
        "clough {}",
        energies[2]
    );
    assert!(
        energies[3] > 0.0 && energies[3] < energies[2],
        "takeda {}",
        energies[3]
    );
    // Peak moment in the loop reaches the backbone at amplitude.
    let params = HysteresisParams {
        model: HysteresisModel::Clough,
        ..Default::default()
    };
    let (pts, _) = hysteresis_loop(&bb, &params, amp, 1, 100);
    let m_max = pts.iter().map(|p| p[1]).fold(0.0, f64::max);
    let (m_bb, _) = bb.moment_tangent(amp);
    assert!(
        (m_max - m_bb).abs() / m_bb < 0.01,
        "peak {m_max} vs backbone {m_bb}"
    );
}

#[test]
fn hysteresis_unloading_stiffness_degrades() {
    let bb = HingeBackbone::new(100.0e3, 110.0e3, 0.005, 0.02);
    let params = HysteresisParams {
        model: HysteresisModel::Clough,
        alpha: 0.5,
        ..Default::default()
    };
    let mut st = HysteresisState::default();
    // Load to 4*theta_y in steps, then unload a little: tangent
    // should be kh*(1/4)^0.5 = kh/2.
    for i in 1..=20 {
        let th = 4.0 * bb.theta_y * i as f64 / 20.0;
        st = hysteresis_eval(&bb, &params, &st, th).state;
    }
    let ev = hysteresis_eval(&bb, &params, &st, st.theta - 0.0005);
    let kh = bb.elastic_stiffness();
    assert!(
        (ev.tangent - 0.5 * kh).abs() / kh < 0.05,
        "k_un {} vs {}",
        ev.tangent,
        0.5 * kh
    );
}
