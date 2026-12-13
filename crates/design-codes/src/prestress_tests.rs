use super::*;

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

#[test]
fn defaults_match_code_tables() {
    let s = StrandProperties::default();
    assert_eq!(s.fpk, 1860.0);
    assert_eq!(s.ep, 1.95e5);
    assert!(close(s.sigma_con_limit(false, false), 1395.0, 1e-9));
    assert!(close(s.sigma_con_limit(true, false), 1302.0, 1e-9));
    assert!(close(s.sigma_con_limit(false, true), 1488.0, 1e-9));
    let t = DuctFrictionTable::default();
    let c = t.coefficients(DuctType::CorrugatedMetal, false, false, RangePick::Upper);
    assert_eq!((c.mu, c.k), (0.25, 0.0015));
    let c = t.coefficients(DuctType::CorrugatedPlastic, false, false, RangePick::Lower);
    assert_eq!((c.mu, c.k), (0.15, 0.0015));
    let c = t.coefficients(DuctType::CorrugatedMetal, true, false, RangePick::Upper);
    assert_eq!(c.mu, 0.50);
    let c = t.coefficients(DuctType::ExternalHdpe, false, true, RangePick::Mid);
    assert!(close(c.mu, 0.09, 1e-12) && c.k == 0.0);
    let a = AnchorSlipTable::default();
    assert_eq!(a.slip(AnchorType::WedgeWithPressure), 4.0);
    assert_eq!(a.slip(AnchorType::WedgeWithoutPressure), 6.0);
    for p in [
        StrandProperties::provenance(),
        DuctFrictionTable::provenance(),
        AnchorSlipTable::provenance(),
        RelaxationParams::provenance(),
        CreepShrinkageLossParams::provenance(),
        ElasticShorteningParams::provenance(),
        TemperatureLossParams::provenance(),
    ] {
        assert!(!p.is_empty());
        assert!(p.iter().all(|i| !i.source.is_empty()));
    }
}

/// σcon = 1395, μ = 0.25, k = 0.0015, θ = 0.3, x = 20 m →
/// σl1 = 1395(1 − e^−0.105) = 139.04 MPa.
#[test]
fn friction_hand_calc() {
    let l1 = friction_loss(1395.0, 0.25, 0.3, 0.0015, 20.0);
    assert!(close(l1, 139.04, 0.01), "{l1}");
}

/// Appendix G: σl = 1395 − 139.04 at l = 20 m, ΣΔl = 6, Ep = 1.95e5 →
/// Δσd = 0.006952 MPa/mm, lf = √(1.17e6/0.006952) = 12 973 mm,
/// Δσ = 2Δσd·lf = 180.4 MPa.
#[test]
fn appendix_g_hand_calc() {
    let s_l = 1395.0 - friction_loss(1395.0, 0.25, 0.3, 0.0015, 20.0);
    let (lf, ds) = appendix_g_anchor_set(1395.0, s_l, 20.0, 6.0, 1.95e5);
    assert!(close(lf, 12.973, 0.005), "{lf}");
    assert!(close(ds, 180.4, 0.2), "{ds}");
    // Short tendon (lf > l): L = 5 m straight, k = 0.0015 →
    // Δσd = 1395(1 − e^−0.0075)/5000, Δσ' = (ΣΔl·Ep + Δσd l²)/l = 244.4.
    let s_l = 1395.0 * (-0.0075f64).exp();
    let (lf, ds) = appendix_g_anchor_set(1395.0, s_l, 5.0, 6.0, 1.95e5);
    assert!(lf > 5.0);
    assert!(close(ds, 244.42, 0.05), "{ds}");
    // Straight tendon formula 6.2.3.
    assert!(close(
        anchorage_loss_straight(6.0, 1.95e5, 5000.0),
        234.0,
        1e-9
    ));
}

fn stations(l: f64, n: usize) -> Vec<f64> {
    (0..=n).map(|i| l * i as f64 / n as f64).collect()
}

#[test]
fn tendon_losses_numerical_vs_appendix_g() {
    // Straight 40 m tendon, k only → nearly linear friction: all methods agree.
    let prof = TendonProfile::polyline(&[(0.0, 0.0, 0.0), (40.0, 0.0, 0.0)]);
    let st = stations(40.0, 400);
    let mut inp = TendonLossInput {
        friction: FrictionCoefficients {
            mu: 0.25,
            k: 0.0015,
        },
        sigma_con: 1395.0,
        ..Default::default()
    };
    let mut res = Vec::new();
    for m in [
        AnchorSetMethod::AppendixG,
        AnchorSetMethod::MirrorNumerical,
        AnchorSetMethod::ExponentialNumerical,
    ] {
        inp.anchor_method = m;
        res.push(tendon_instant_losses(&prof, &inp, &st));
    }
    let a0 = res[0].stations[0].loss_anchorage;
    for r in &res {
        assert!(
            close(r.lf_start, res[0].lf_start, 0.01 * res[0].lf_start),
            "{} {}",
            r.lf_start,
            res[0].lf_start
        );
        assert!(close(r.stations[0].loss_anchorage, a0, 0.01 * a0));
        // Far end unaffected.
        assert!(r.stations[400].loss_anchorage.abs() < 1e-9);
    }
    // Friction at the end = 1395(1 − e^−0.06).
    let f = res[0].stations[400].loss_friction;
    assert!(close(f, 1395.0 * (1.0 - (-0.06f64).exp()), 1e-6), "{f}");
    // Area condition for the mirror method: ∫Δσ ds = ΣΔl·Ep (trapezoid).
    let r = &res[1];
    let mut area = 0.0;
    for w in r.stations.windows(2) {
        area += 0.5
            * (w[0].loss_anchorage + w[1].loss_anchorage)
            * (w[1].length_from_start - w[0].length_from_start)
            * 1000.0;
    }
    assert!(close(area, 6.0 * 1.95e5, 0.005 * 6.0 * 1.95e5), "{area}");

    // Short tendon: lf > l; anchor loss equals the trapezoid Δσ'.
    let prof = TendonProfile::polyline(&[(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)]);
    inp.friction = FrictionCoefficients { mu: 0.0, k: 0.0015 };
    inp.anchor_method = AnchorSetMethod::MirrorNumerical;
    let r = tendon_instant_losses(&prof, &inp, &stations(5.0, 50));
    assert!(r.lf_start > 5.0);
    assert!(
        close(r.stations[0].loss_anchorage, 244.42, 0.1),
        "{}",
        r.stations[0].loss_anchorage
    );
}

#[test]
fn parabola_angles_and_both_end_jacking() {
    // Symmetric parabola L = 30 m, sag 0.3 m: θ_total = 2·atan(4e/L).
    let prof = TendonProfile::symmetric_parabola(30.0, 0.0, -0.3);
    let st = stations(30.0, 60);
    let al = prof.cumulative_angle_length(&st, AngleRule::Spatial, LengthRule::ArcLength);
    let th = al.last().unwrap().0;
    assert!(close(th, 2.0 * (0.04f64).atan(), 1e-9), "{th}");
    let alp = prof.cumulative_angle_length(&st, AngleRule::SrssProjections, LengthRule::Projected);
    assert!(close(alp.last().unwrap().0, th, 1e-9));
    assert!(close(alp.last().unwrap().1, 30.0, 1e-12));
    // Arc length of a shallow parabola ≈ L(1 + 8/3 (e/L)²).
    assert!(close(
        al.last().unwrap().1,
        30.0 * (1.0 + 8.0 / 3.0 * 1e-4),
        1e-4
    ));
    // Polyline kinks.
    let pl = polyline_angle_length(&[[0.0, 0.0, 0.0], [10.0, -1.0, 0.0], [20.0, -1.0, 0.0]]);
    assert!(close(pl[2].0, 0.1f64.atan(), 1e-12));
    let prof_k = TendonProfile::polyline(&[(0.0, 0.0, 0.0), (10.0, -1.0, 0.0), (20.0, -1.0, 0.0)]);
    let a = prof_k.cumulative_angle_length(
        &[5.0, 10.0, 15.0],
        AngleRule::Spatial,
        LengthRule::ArcLength,
    );
    assert!(
        a[0].0.abs() < 1e-12 && close(a[1].0, 0.1f64.atan(), 1e-12) && close(a[2].0, a[1].0, 1e-12)
    );
    // Both-end jacking is symmetric.
    let inp = TendonLossInput {
        jacking: JackingEnds::Both,
        ..Default::default()
    };
    let r = tendon_instant_losses(&prof, &inp, &st);
    for i in 0..=60 {
        let a = r.stations[i].sigma_after_anchorage;
        let b = r.stations[60 - i].sigma_after_anchorage;
        assert!(close(a, b, 1e-6), "{i}: {a} {b}");
    }
    assert!(close(r.lf_start, r.lf_end, 1e-9));
}

#[test]
fn elastic_relaxation_creep_losses_hand_calc() {
    let es = ElasticShorteningParams::default();
    let alpha = 1.95e5 / 3.45e4;
    let l4 = es.post_tension_simplified(alpha, 10, 1.2);
    assert!(close(l4, 30.52, 0.01), "{l4}");
    // Average of the exact per-tendon losses equals the simplified value.
    let avg: f64 = (1..=10)
        .map(|i| es.post_tension_ith(alpha, 10, i, 1.2))
        .sum::<f64>()
        / 10.0;
    assert!(close(avg, l4, 1e-9));
    assert!(close(es.pretension(alpha, 8.0), 45.217, 0.001));

    let rp = RelaxationParams::default();
    let l5 = rp.strand_loss(
        1200.0,
        1860.0,
        JackingProcedure::OneTime,
        RelaxationClass::Low,
    );
    assert!(close(l5, 27.174, 0.001), "{l5}");
    assert_eq!(
        rp.strand_loss(
            900.0,
            1860.0,
            JackingProcedure::OneTime,
            RelaxationClass::Low
        ),
        0.0
    );
    assert!(close(
        rp.bar_loss(1000.0, JackingProcedure::Overstress),
        35.0,
        1e-9
    ));
    assert!(close(rp.time_ratio_at(15.0), 0.675, 1e-12));
    assert!(close(rp.time_ratio_at(1.0), 0.25, 1e-12));
    assert_eq!(rp.time_ratio_at(100.0), 1.0);

    let cs = CreepShrinkageLossParams::default();
    let l6 = cs.loss(1.95e5, 0.2e-3, 5.65, 10.0, 1.6, 0.01, 2.5, 0.0);
    assert!(close(l6, 84.70, 0.01), "{l6}");
    // σpc clamp at 0.5 f'cu.
    let l6c = cs.loss(1.95e5, 0.0, 5.65, 30.0, 1.6, 0.0, 1.0, 40.0);
    assert!(close(l6c, 0.9 * 5.65 * 20.0 * 1.6, 1e-9));
    let (rho, rps) = reinforcement_ratios(2000.0, 0.0, 0.5, 0.0, 4.0e5, 4.0e5 * 0.25);
    assert!(close(rho, 0.005, 1e-12) && close(rps, 2.0, 1e-12));
    let (a, b) = post_tension_loss_groups(1.0, 2.0, 3.0, 4.0, 5.0);
    assert_eq!((a, b), (6.0, 9.0));
    let (a, b) = pretension_loss_groups(1.0, 2.0, 3.0, 4.0, 5.0);
    assert_eq!((a, b), (8.0, 7.0));
    assert!(close(
        TemperatureLossParams::default().loss(40.0, 20.0),
        40.0,
        1e-12
    ));
}

#[test]
fn parabolic_load_formula() {
    assert!(close(
        parabolic_equivalent_load(1.0e6, 0.3, 30.0),
        2_666.666_666,
        1e-3
    ));
}

fn constant_tendon(prof: &TendonProfile, p: f64) -> impl Fn(f64) -> ElementTendonPoint + '_ {
    move |x| {
        let t = prof.eval(x);
        ElementTendonPoint {
            ey: t.y,
            ez: t.z,
            dey: t.dy,
            dez: t.dz,
            force: p,
        }
    }
}

#[test]
fn straight_eccentric_tendon_vector() {
    let prof = TendonProfile::polyline(&[(0.0, 0.2, -0.1), (10.0, 0.2, -0.1)]);
    let p = 1.0e6;
    let f = element_equivalent_nodal_loads(10.0, 0.0, 10.0, &[], 2, &constant_tendon(&prof, p));
    let exp = [
        p,
        0.0,
        0.0,
        0.0,
        -0.1 * p,
        -0.2 * p,
        -p,
        0.0,
        0.0,
        0.0,
        0.1 * p,
        0.2 * p,
    ];
    // Anchor at y = ey, z = ez: Mz = −ey·P, My = +ez·P at node i.
    for k in 0..12 {
        assert!(close(f[k], exp[k], 1e-6 * p), "{k}: {} vs {}", f[k], exp[k]);
    }
}

#[test]
fn parabola_matches_uniform_load_plus_anchors() {
    // One element L = 30, sag 0.3 (e/L = 0.01), anchors on the axis.
    let l = 30.0;
    let prof = TendonProfile::symmetric_parabola(l, 0.0, -0.3);
    let p = 1.0e6;
    let f = element_equivalent_nodal_loads(l, 0.0, l, &[], 4, &constant_tendon(&prof, p));
    let q = parabolic_equivalent_load(p, 0.3, l);
    // Consistent loads of an upward q (frame3d UniformY) + anchor forces
    // P·t at the ends (t = (1, ∓4e/L)/s').
    let sp = (1.0f64 + 0.04 * 0.04).sqrt();
    let exp = [
        p / sp,
        -0.04 * p / sp + q * l / 2.0,
        0.0,
        0.0,
        0.0,
        q * l * l / 12.0,
        -p / sp,
        -0.04 * p / sp + q * l / 2.0,
        0.0,
        0.0,
        0.0,
        -q * l * l / 12.0,
    ];
    for k in 0..12 {
        assert!(
            close(f[k], exp[k], 0.01 * q * l * l / 12.0),
            "{k}: {} vs {}",
            f[k],
            exp[k]
        );
    }
    assert!(close(f[5], 2.0 * p * 0.3 / 3.0, 0.01 * 2.0e5));
}

/// Element self-equilibrium (ΣF = 0, ΣM = 0) with friction and a 3-D
/// profile; interior nodes cancel for a straight tendon of constant force.
#[test]
fn chain_loads_equilibrium_and_cancellation() {
    let prof = TendonProfile::new(vec![
        QuadSegment::parabola_to_vertex(0.0, 0.0, 12.0, -0.8, 0.0),
        QuadSegment::parabola_from_vertex(12.0, -0.8, 30.0, 0.2, 0.0),
    ]);
    let mut prof3 = prof.clone();
    prof3.segments[0].z = [0.1, 0.01, 0.0005];
    prof3.segments[1].z = [0.1 + 0.12 + 0.0005 * 144.0, 0.01 + 0.012, -0.001];
    let st = stations(30.0, 300);
    let r = tendon_instant_losses(&prof3, &TendonLossInput::default(), &st);
    let xs: Vec<f64> = r.stations.iter().map(|s| s.x).collect();
    let sg: Vec<f64> = r
        .stations
        .iter()
        .map(|s| s.sigma_after_anchorage * 140.0 * 12.0)
        .collect();
    let force = |x: f64| interp1(&xs, &sg, x);
    let els: Vec<ChainElement> = (0..6)
        .map(|i| ChainElement {
            x_i: 5.0 * i as f64,
            x_j: 5.0 * (i + 1) as f64,
        })
        .collect();
    let v = chain_equivalent_nodal_loads(&prof3, &els, &force, 8);
    for (e, f) in els.iter().zip(&v) {
        let l = e.x_j - e.x_i;
        let fmax = f.iter().fold(0.0f64, |a, b| a.max(b.abs()));
        let tol = 1e-8 * fmax;
        assert!(close(f[0] + f[6], 0.0, tol));
        assert!(close(f[1] + f[7], 0.0, tol));
        assert!(close(f[2] + f[8], 0.0, tol));
        assert!(close(f[3] + f[9], 0.0, tol));
        // Moments about node i: My − x·Fz, Mz + x·Fy.
        assert!(close(f[4] + f[10] - l * f[8], 0.0, tol), "{f:?}");
        assert!(close(f[5] + f[11] + l * f[7], 0.0, tol), "{f:?}");
    }
    // Straight inclined tendon, constant force, 3 elements: interior nodes
    // cancel exactly.
    let line = TendonProfile::polyline(&[(0.0, 0.3, 0.0), (9.0, -0.3, 0.1)]);
    let els: Vec<ChainElement> = (0..3)
        .map(|i| ChainElement {
            x_i: 3.0 * i as f64,
            x_j: 3.0 * (i + 1) as f64,
        })
        .collect();
    let v = chain_equivalent_nodal_loads(&line, &els, &|_| 1.0e6, 2);
    for k in 0..6 {
        assert!((v[0][6 + k] + v[1][k]).abs() < 1e-3, "{k}");
        assert!((v[1][6 + k] + v[2][k]).abs() < 1e-3, "{k}");
    }
    // Tendon partly outside the chain range / element outside → zeros.
    let v = chain_equivalent_nodal_loads(
        &line,
        &[ChainElement {
            x_i: 10.0,
            x_j: 12.0,
        }],
        &|_| 1.0e6,
        2,
    );
    assert!(v[0].iter().all(|x| *x == 0.0));
}

/// Internal anchor: tendon from x = 2 m to the end of a 6 m element gives the
/// anchor force as a point load distributed by the Hermite shapes.
#[test]
fn internal_anchor_point_load() {
    let prof = TendonProfile::polyline(&[(2.0, 0.0, 0.0), (6.0, 0.0, 0.0)]);
    let p = 1000.0;
    let f = element_equivalent_nodal_loads(6.0, 2.0, 6.0, &[], 2, &constant_tendon(&prof, p));
    // Axial point load +P at ξ = 1/3 shared linearly, and the −P at node j.
    assert!(close(f[0], p * (2.0 / 3.0), 1e-9));
    assert!(close(f[6], p / 3.0 - p, 1e-9));
}
