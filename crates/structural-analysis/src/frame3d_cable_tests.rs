//! P10 cable validation: Ernst modulus, elastic catenary vs closed form,
//! pretensioned string (large displacement), unknown load factor vs a hand
//! solved system, funicular H = wL²/(8f).

use super::*;
use crate::frame3d::{Dof3D, FrameSection3D};

#[test]
fn ernst_modulus_matches_formula_and_catenary_tangent() {
    // E 195 GPa, γ 78.5 kN/m³, L_h 200 m, σ 600 MPa → 191.4498 GPa.
    let e = ernst_modulus(1.95e11, 7.85e4, 200.0, 6.0e8);
    assert!((e - 191_449_791_843.236_63).abs() < 1.0, "{e}");
    // Slack: E returned unchanged.
    assert_eq!(ernst_modulus(1.95e11, 7.85e4, 200.0, 0.0), 1.95e11);
    // The chord stiffness of a taut horizontal catenary approaches the
    // Ernst truss E_eq·A/L (both linearise the sag effect).
    let (a, ea) = (5.0e-3, 1.95e11 * 5.0e-3);
    let w = 7.85e4 * a;
    let lh = 200.0;
    let sigma = 6.0e8;
    let l0 = Catenary::l0_for_horizontal(ea, w, lh, 0.0, sigma * a).unwrap();
    let st = Catenary { l0, ea, w }.solve(lh, 0.0, None).unwrap();
    let k_cat = st.k[0][0];
    let k_ernst = ernst_modulus(1.95e11, 7.85e4, lh, st.f1 / a) * a / lh;
    // Agreement to σ/E (= 0.31 %: the catenary refers EA to the unstressed
    // length L0 = L/(1 + σ/E), the Ernst truss to the chord L).
    let rel = (k_cat - k_ernst) / k_ernst;
    assert!(
        rel > 0.0 && rel < 1.2 * sigma / 1.95e11,
        "catenary {k_cat} vs Ernst {k_ernst} ({rel})"
    );
    eprintln!("Ernst check: catenary {k_cat:.1} N/m, Ernst {k_ernst:.1} N/m, rel {rel:.5}");
}

#[test]
fn inextensible_catenary_matches_closed_form() {
    // Level supports, span 100 m, w = 50 N/m, H = 2 kN:
    // L0 = 2H/w·sinh(wl/2H), sag f = H/w·(cosh(wl/2H) − 1).
    let (l, w, h) = (100.0f64, 50.0, 2000.0);
    let c = w * l / (2.0 * h);
    let l0 = 2.0 * h / w * c.sinh();
    let sag = h / w * (c.cosh() - 1.0);
    let cat = Catenary { l0, ea: 1.0e18, w };
    let st = cat.solve(l, 0.0, None).unwrap();
    assert!((st.f1 - h).abs() / h < 1e-9, "H {}", st.f1);
    // Vertical reactions w·L0/2 each; end tension √(H² + V²).
    assert!((st.f2 - w * l0 / 2.0).abs() < 1e-6 * w * l0);
    assert!((st.t_i - (h * h + (w * l0 / 2.0).powi(2)).sqrt()).abs() < 1e-6 * st.t_i);
    let prof = cat.profile(&st, 200);
    let mid = prof[100];
    assert!(
        (mid.0 - l / 2.0).abs() < 1e-6 && (mid.1 + sag).abs() < 1e-6 * sag,
        "{mid:?} vs sag {sag}"
    );
    // Inclined chord: the solved forces reproduce the chord exactly.
    let st2 = Catenary {
        l0: 130.0,
        ea: 2.0e8,
        w,
    }
    .solve(100.0, 40.0, None)
    .unwrap();
    let ([gh, gy], _) = Catenary {
        l0: 130.0,
        ea: 2.0e8,
        w,
    }
    .geometry(st2.f1, st2.f2);
    assert!((gh - 100.0).abs() < 1e-9 && (gy - 40.0).abs() < 1e-9);
}

#[test]
fn nonlinear_single_catenary_reactions_match_closed_form() {
    let (l, w, h) = (100.0f64, 50.0, 2000.0);
    let c = w * l / (2.0 * h);
    let l0 = 2.0 * h / w * c.sinh();
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(l, 0.0, 0.0).unwrap();
    m.fix_node(a).unwrap();
    m.fix_node(b).unwrap();
    let cab = CableElement3D {
        node_i: a,
        node_j: b,
        ea: 1.0e18,
        w,
        l0,
        formulation: CableFormulation::Catenary,
    };
    let r = solve_cable_nonlinear(&m, &[cab], &CableNlOptions::default()).unwrap();
    assert!(r.converged);
    // Support at a: cable pulls toward +X (reaction −H) and down.
    assert!(
        (r.result.reactions[0] + h).abs() < 1e-6 * h,
        "Rx {}",
        r.result.reactions[0]
    );
    assert!(
        (r.result.reactions[1] - w * l0 / 2.0).abs() < 1e-6 * w * l0,
        "Ry {}",
        r.result.reactions[1]
    );
    assert!((r.cables[0].h - h).abs() < 1e-6 * h);
}

#[test]
fn pretensioned_string_with_point_load_matches_analytic() {
    // Weightless cable 2a = 20 m, EA = 2e7 N, pretension T0 = 50 kN; a
    // midspan load P gives δ with P = 2·T·δ/l, T = EA(l − L0)/L0,
    // l = √(a² + δ²), L0 = a/(1 + T0/EA).
    let (a, ea, t0) = (10.0f64, 2.0e7, 5.0e4);
    let l0 = a / (1.0 + t0 / ea);
    let delta = 0.6;
    let lc = (a * a + delta * delta).sqrt();
    let t = ea * (lc - l0) / l0;
    let p = 2.0 * t * delta / lc;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(a, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0 * a, 0.0, 0.0).unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n2).unwrap();
    m.fix_dof(n1, Dof3D::Uz, 0.0).unwrap();
    m.add_nodal_load(n1, 0.0, -p, 0.0, 0.0, 0.0, 0.0).unwrap();
    let mk = |i, j| CableElement3D {
        node_i: i,
        node_j: j,
        ea,
        w: 0.0,
        l0,
        formulation: CableFormulation::Truss,
    };
    let r =
        solve_cable_nonlinear(&m, &[mk(n0, n1), mk(n1, n2)], &CableNlOptions::default()).unwrap();
    assert!(r.converged, "{:?}", r.history);
    let uy = r.result.displacements[n1 * 6 + 1];
    assert!((uy + delta).abs() < 1e-8, "δ {uy} vs {delta}");
    assert!((r.cables[0].t_i - t).abs() < 1e-6 * t);
    // Linear theory would give no stiffness at all for the unstressed
    // string; the pretension carries the load (sanity: δ ≪ a).
    assert!(delta / a < 0.1);
}

#[test]
fn tension_only_truss_goes_slack() {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, -5.0, 0.0).unwrap();
    m.fix_node(a).unwrap();
    m.fix_dof(b, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(b, Dof3D::Uz, 0.0).unwrap();
    // Hanger with a short beam spring below: upward load would compress.
    let s = FrameSection3D::new(2.0e11, 8.0e10, 1.0e-2, 1e-6, 1e-6, 1e-6).unwrap();
    let c = m.add_node(0.0, -10.0, 0.0).unwrap();
    m.fix_node(c).unwrap();
    m.add_member(b, c, s, [0.0, 0.0, 1.0]).unwrap();
    m.add_nodal_load(b, 0.0, 1.0e4, 0.0, 0.0, 0.0, 0.0).unwrap();
    let cab = CableElement3D {
        node_i: a,
        node_j: b,
        ea: 1.0e8,
        w: 0.0,
        l0: 5.0,
        formulation: CableFormulation::Truss,
    };
    let r = solve_cable_nonlinear(
        &m,
        &[cab],
        &CableNlOptions {
            beam_geometric: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(r.converged);
    assert!(r.cables[0].slack && r.cables[0].t_i == 0.0);
    // The beam takes the full load: δ = P·L/(EA) up (tension in the beam).
    let uy = r.result.displacements[b * 6 + 1];
    assert!((uy - 1.0e4 * 5.0 / (2.0e11 * 1.0e-2)).abs() < 1e-9, "{uy}");
}

#[test]
fn unknown_load_factor_two_cables_matches_hand_solution() {
    // Simply supported beam L = 30 m, EI; vertical cables (fixed top) at
    // L/3 and 2L/3 with unit pretension cases.  Target: zero deflection at
    // both cable points under q.  With w = 0 the cable forces T = x·T_u
    // must balance the beam: F·T = w_q → x = F⁻¹·w_q / T_u.
    let (l, e, iy, q) = (30.0f64, 3.45e10, 2.0, 1.0e5);
    let ei = e * iy;
    let (x1, x2) = (l / 3.0, 2.0 * l / 3.0);
    let f_ab = |x: f64, a: f64| {
        // deflection at x from a unit load at a (x ≤ a): b x (L² − b² − x²)/(6 L EI)
        let (x, a) = if x <= a { (x, a) } else { (l - x, l - a) };
        let b = l - a;
        b * x * (l * l - b * b - x * x) / (6.0 * l * ei)
    };
    let wq = |x: f64| q * x * (l.powi(3) - 2.0 * l * x * x + x.powi(3)) / (24.0 * ei);
    let fm = [[f_ab(x1, x1), f_ab(x1, x2)], [f_ab(x2, x1), f_ab(x2, x2)]];
    let det = fm[0][0] * fm[1][1] - fm[0][1] * fm[1][0];
    let (b1, b2) = (wq(x1), wq(x2));
    let t_hand = [
        (fm[1][1] * b1 - fm[0][1] * b2) / det,
        (fm[0][0] * b2 - fm[1][0] * b1) / det,
    ];
    let tu = 1.0e3;

    // FE: beam (3 elements) + 2 vertical truss cables as frame members with
    // released ends; unit pretension = thermal strain −T_u/(EA).
    let sec = FrameSection3D::new(e, 1.4e10, 6.0, iy, 40.0, 5.0).unwrap();
    let cs = FrameSection3D::new(1.95e11, 7.5e10, 4.0e-3, 1e-9, 1e-9, 1e-9).unwrap();
    let ea_c = 1.95e11 * 4.0e-3;
    let build = |case: usize| {
        let mut m = FrameModel3D::new();
        let n: Vec<usize> = (0..4)
            .map(|k| m.add_node(k as f64 * l / 3.0, 0.0, 0.0).unwrap())
            .collect();
        let tops = [
            m.add_node(x1, 20.0, 0.0).unwrap(),
            m.add_node(x2, 20.0, 0.0).unwrap(),
        ];
        for k in 0..3 {
            m.add_member(n[k], n[k + 1], sec, [0.0, 0.0, -1.0]).unwrap();
            if case == 0 {
                m.add_uniform_z(k, -q).unwrap();
            }
        }
        for (k, t) in tops.iter().enumerate() {
            let mi = m.add_member(n[k + 1], *t, cs, [1.0, 0.0, 0.0]).unwrap();
            m.set_member_releases(
                mi,
                crate::frame3d::EndReleases3D::from_array([false, true, true, true, true, true]),
            )
            .unwrap();
            m.fix_node(*t).unwrap();
            if case == k + 1 {
                m.add_thermal_load(mi, -tu / ea_c, 0.0, 0.0).unwrap();
            }
        }
        m.fix_dof(n[0], Dof3D::Ux, 0.0).unwrap();
        for nd in [n[0], n[3]] {
            m.fix_dof(nd, Dof3D::Uy, 0.0).unwrap();
            m.fix_dof(nd, Dof3D::Uz, 0.0).unwrap();
            m.fix_dof(nd, Dof3D::Rx, 0.0).unwrap();
        }
        for nd in [n[1], n[2]] {
            m.fix_dof(nd, Dof3D::Uz, 0.0).unwrap();
        }
        FrameSolver3D::from_model(&m).unwrap().solve().unwrap()
    };
    let r: Vec<FrameAnalysisResult3D> = (0..3).map(build).collect();
    let uy = |r: &FrameAnalysisResult3D, node: usize| r.displacements[node * 6 + 1];
    let cons: Vec<UlfConstraint> = [1usize, 2]
        .iter()
        .map(|&nd| UlfConstraint {
            base: uy(&r[0], nd),
            coeffs: vec![uy(&r[1], nd), uy(&r[2], nd)],
            bound: UlfBound::Equal(0.0),
        })
        .collect();
    let sol =
        solve_unknown_load_factors(&[1.0, 1.0], &[(None, None), (None, None)], &cons).unwrap();
    for k in 0..2 {
        let t = sol.factors[k] * tu;
        assert!(
            (t - t_hand[k]).abs() / t_hand[k] < 1e-6,
            "cable {k}: {t} vs hand {}",
            t_hand[k]
        );
    }
    // Inequality: with an upper bound on factor 1 below the equality
    // solution the active set moves the deficit to a relaxed constraint.
    let cons2 = vec![
        UlfConstraint {
            bound: UlfBound::Range(-1e-3, 1e-3),
            ..cons[0].clone()
        },
        UlfConstraint {
            bound: UlfBound::Range(-1e-3, 1e-3),
            ..cons[1].clone()
        },
    ];
    let sol2 =
        solve_unknown_load_factors(&[1.0, 1.0], &[(None, None), (None, None)], &cons2).unwrap();
    for v in &sol2.responses {
        assert!(v.abs() <= 1e-3 + 1e-12, "{v}");
    }
    assert!(sol2.objective < sol.objective);
}

#[test]
fn unknown_load_factor_pure_qp_cases() {
    // min x² + y² s.t. x + y = 2 → (1, 1); with x ≤ 0.5 → (0.5, 1.5).
    let c = UlfConstraint {
        base: 0.0,
        coeffs: vec![1.0, 1.0],
        bound: UlfBound::Equal(2.0),
    };
    let s = solve_unknown_load_factors(
        &[1.0, 1.0],
        &[(None, None), (None, None)],
        std::slice::from_ref(&c),
    )
    .unwrap();
    assert!((s.factors[0] - 1.0).abs() < 1e-12 && (s.factors[1] - 1.0).abs() < 1e-12);
    let s =
        solve_unknown_load_factors(&[1.0, 1.0], &[(None, Some(0.5)), (None, None)], &[c]).unwrap();
    assert!(
        (s.factors[0] - 0.5).abs() < 1e-12 && (s.factors[1] - 1.5).abs() < 1e-12,
        "{:?}",
        s.factors
    );
    // Weighted: min x² + 4y² s.t. x + y ≥ 5 → x = 4, y = 1.
    let c = UlfConstraint {
        base: 0.0,
        coeffs: vec![1.0, 1.0],
        bound: UlfBound::Lower(5.0),
    };
    let s = solve_unknown_load_factors(&[1.0, 4.0], &[(None, None), (None, None)], &[c]).unwrap();
    assert!(
        (s.factors[0] - 4.0).abs() < 1e-12 && (s.factors[1] - 1.0).abs() < 1e-12,
        "{:?}",
        s.factors
    );
}

#[test]
fn funicular_shape_uniform_and_hangers() {
    // Uniform: H = wL²/(8f), parabola y = −4f·x(L − x)/L².
    let (l, w, f) = (400.0, 1.2e5, 40.0);
    let xs: Vec<f64> = (0..=8).map(|k| l * k as f64 / 8.0).collect();
    let (h, ys) = funicular_shape(l, 0.0, w, &[], l / 2.0, f, &xs).unwrap();
    assert!((h - w * l * l / (8.0 * f)).abs() < 1e-6 * h);
    for (x, y) in xs.iter().zip(&ys) {
        assert!((y + 4.0 * f * x * (l - x) / (l * l)).abs() < 1e-9);
    }
    // 19 equal hangers: H = M_mid / f.
    let p = 2.0e6;
    let loads: Vec<(f64, f64)> = (1..20).map(|k| (l * k as f64 / 20.0, p)).collect();
    let (h2, _) = funicular_shape(l, 0.0, 0.0, &loads, l / 2.0, f, &xs).unwrap();
    let m_mid: f64 = loads
        .iter()
        .map(|&(a, p)| {
            if a <= l / 2.0 {
                p * a / 2.0
            } else {
                p * (l - a) / 2.0
            }
        })
        .sum();
    assert!((h2 - m_mid / f).abs() < 1e-6 * h2);
    // A single hanger gives no sag at a support control point → error.
    assert!(funicular_shape(l, 0.0, 0.0, &[(100.0, p)], 0.0, f, &xs).is_err());
}

#[test]
fn taut_catenary_converges_without_round_off_floor() {
    // Suspension main-cable segment: H/w ≈ 5900 m ≫ chord (20 m).
    let (ea, w, lh, ly, h) = (4.875e10, 19.6e3, 20.0, 7.6, 1.16e8);
    let l0 = Catenary::l0_for_horizontal(ea, w, lh, ly, h).unwrap();
    let st = Catenary { l0, ea, w }.solve(lh, ly, None).unwrap();
    assert!((st.f1 - h).abs() < 1e-7 * h, "H {}", st.f1);
    let ([gx, gy], _) = Catenary { l0, ea, w }.geometry(st.f1, st.f2);
    assert!((gx - lh).abs() < 1e-11 && (gy - ly).abs() < 1e-11);
    // Elastic estimate of L0 (sag negligible): chord / (1 + T/EA).
    let chord = (lh * lh + ly * ly).sqrt();
    let t_mean = 0.5 * (st.t_i + st.t_j);
    assert!((l0 - chord / (1.0 + t_mean / ea)).abs() < 1e-5, "L0 {l0}");
}

/// Z-up option (`vertical_axis = 2`): the same structure rotated by
/// (x, y, z) → (x, −z, y) gives the rotated displacements / reactions and
/// the same cable forces to round-off (the cable formulation itself is an
/// exact signed permutation; the global solve sees the DOFs of a node in a
/// different order, so only round-off-level differences remain).
#[test]
fn z_up_vertical_axis_matches_rotated_y_up_model() {
    let rot = |p: [f64; 3]| [p[0], -p[2], p[1]];
    let build = |zup: bool| {
        let r = |p: [f64; 3]| if zup { rot(p) } else { p };
        let mut m = FrameModel3D::new();
        let pts = [
            [0.0, 0.0, 0.0],
            [60.0, 25.0, 4.0],
            [120.0, 5.0, -3.0],
            [60.0, -30.0, 4.0],
        ];
        let n: Vec<usize> = pts
            .iter()
            .map(|p| {
                let q = r(*p);
                m.add_node(q[0], q[1], q[2]).unwrap()
            })
            .collect();
        m.fix_node(n[0]).unwrap();
        m.fix_node(n[2]).unwrap();
        m.fix_node(n[3]).unwrap();
        // Rotational DOFs of the cable-only node.
        for d in [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
            m.fix_dof(n[1], d, 0.0).unwrap();
        }
        let f = r([2.0e3, -8.0e3, 1.0e3]);
        m.add_nodal_load(n[1], f[0], f[1], f[2], 0.0, 0.0, 0.0)
            .unwrap();
        let cab = |i: usize, j: usize, l0: f64, formulation| CableElement3D {
            node_i: n[i],
            node_j: n[j],
            ea: 2.0e9,
            w: 400.0,
            l0,
            formulation,
        };
        let cables = [
            cab(0, 1, 64.0, CableFormulation::Catenary),
            cab(1, 2, 63.0, CableFormulation::Catenary),
            cab(3, 1, 54.9, CableFormulation::Truss),
        ];
        let opts = CableNlOptions {
            vertical_axis: if zup { 2 } else { 1 },
            ..Default::default()
        };
        solve_cable_nonlinear(&m, &cables, &opts).unwrap()
    };
    let (a, b) = (build(false), build(true));
    assert!(a.converged && b.converged);
    for (ca, cb) in a.cables.iter().zip(&b.cables) {
        for (x, y) in [
            (ca.t_i, cb.t_i),
            (ca.t_j, cb.t_j),
            (ca.h, cb.h),
            (ca.chord, cb.chord),
        ] {
            assert!((x - y).abs() <= 1e-11 * x.abs(), "{ca:?} vs {cb:?}");
        }
        assert_eq!(ca.slack, cb.slack);
    }
    for k in 0..a.result.displacements.len() / 6 {
        let d = |v: &[f64], o: usize| [v[k * 6 + o], v[k * 6 + o + 1], v[k * 6 + o + 2]];
        for o in [0, 3] {
            let (ra, rb) = (
                rot(d(&a.result.displacements, o)),
                d(&b.result.displacements, o),
            );
            assert!(
                (0..3).all(|i| (ra[i] - rb[i]).abs() < 1e-11 * (1.0 + ra[i].abs())),
                "u {k}: {ra:?} vs {rb:?}"
            );
            let (ra, rb) = (rot(d(&a.result.reactions, o)), d(&b.result.reactions, o));
            assert!(
                (0..3).all(|i| (ra[i] - rb[i]).abs() <= 1e-9 * (1.0 + ra[i].abs())),
                "R {k}: {ra:?} vs {rb:?}"
            );
        }
    }
}
