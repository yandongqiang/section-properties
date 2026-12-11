//! Civil NX P7: influence lines, lane / vehicle moving load envelopes
//! (JTG D60-2015) and the Sturm sequence check of the eigen solver.

use structural_analysis::moving::{
    AxleTrain, InfluenceTable, LaneGeometry, MovingCase, MovingLoadModel, ResponseComponent,
    TravelDirection,
};
use structural_analysis::{
    Dof3D, EigenOptions, FrameModel3D, FrameSection3D, FrameSolver3D, MassInput, modal_analysis,
    negative_pivot_count, sturm_count,
};
use design_codes::jtg_d60;

const E: f64 = 3.45e7; // kN/m² (C50)
const G: f64 = 1.44e7;

fn sec() -> FrameSection3D {
    FrameSection3D::new(E, G, 1.2, 0.9, 0.35, 0.5).unwrap()
}

/// Beam along X with supports (vertical Uy) at `supports` (x values);
/// node 0 also restrains Ux, Rx; Uz/Ry restrained everywhere (planar).
fn beam(spans: &[f64], per_span: usize, roller_ux: bool) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let mut x = 0.0;
    let mut sup = vec![0usize];
    let id0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let mut last = id0;
    for &l in spans {
        for k in 1..=per_span {
            let id = m
                .add_node(x + l * k as f64 / per_span as f64, 0.0, 0.0)
                .unwrap();
            m.add_member(last, id, sec(), [0.0, 1.0, 0.0]).unwrap();
            last = id;
        }
        x += l;
        sup.push(last);
    }
    for id in 0..m.n_nodes() {
        m.fix_dof(id, Dof3D::Uz, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Ry, 0.0).unwrap();
    }
    m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(0, Dof3D::Rx, 0.0).unwrap();
    for &s in &sup {
        m.fix_dof(s, Dof3D::Uy, 0.0).unwrap();
    }
    let _ = roller_ux;
    m
}

fn table(m: &FrameModel3D, sub: usize, ecc: f64) -> InfluenceTable {
    let lane = LaneGeometry {
        members: (0..m.n_members()).collect(),
        eccentricity: ecc,
        subdivisions: sub,
    };
    let st = m.lane_stations(&lane).unwrap();
    FrameSolver3D::from_model(m)
        .unwrap()
        .influence_table(&st, [0.0, -1.0, 0.0], ecc)
        .unwrap()
}

fn reaction_y(t: &InfluenceTable, node: usize) -> usize {
    ResponseComponent::Reaction { node, dof: 1 }.index(t.n_nodes)
}

/// Mz at the i end of `member` (local index 5).  Sign: the i-end moment
/// of the member right of a section equals −(sagging moment).
fn moment_i(t: &InfluenceTable, member: usize) -> usize {
    ResponseComponent::MemberForce { member, index: 5 }.index(t.n_nodes)
}

#[test]
fn simply_supported_influence_lines_match_closed_form() {
    let l = 20.0;
    let m = beam(&[l], 20, true);
    let t = table(&m, 2, 0.0);
    let s = t.s();
    // 20 members × 2 segments + 1, interior nodes duplicated (19).
    assert_eq!(s.len(), 60);
    // Left reaction: (L − x)/L.
    let rl = t.line(reaction_y(&t, 0));
    let mut err: f64 = 0.0;
    for (x, r) in s.iter().zip(&rl) {
        err = err.max((r - (l - x) / l).abs());
    }
    assert!(err < 1e-9, "reaction IL err {err}");
    // Midspan moment: x(L−a)/L (x ≤ a), a(L−x)/L; a = 10 → member 10 i end.
    let a = 10.0;
    let mm = t.line(moment_i(&t, 10));
    let mut err: f64 = 0.0;
    for (x, v) in s.iter().zip(&mm) {
        let exact = if *x <= a {
            x * (l - a) / l
        } else {
            a * (l - x) / l
        };
        err = err.max((-v - exact).abs());
    }
    assert!(err < 1e-8, "moment IL err {err}");
    // Shear at quarter span (member 5 i end, local Fy): −x/L left,
    // (L−x)/L right of the section (sign of the right-member i end).
    let sh = t.line(
        ResponseComponent::MemberForce {
            member: 5,
            index: 1,
        }
        .index(t.n_nodes),
    );
    for (x, v) in s.iter().zip(&sh) {
        if (x - 5.0).abs() < 1e-9 {
            continue;
        }
        let exact = if *x < 5.0 { -x / l } else { (l - x) / l };
        assert!(
            (v.abs() - exact.abs()).abs() < 1e-8,
            "shear x={x} {v} vs {exact}"
        );
    }
}

#[test]
fn two_span_continuous_influence_lines_match_closed_form() {
    let l = 10.0;
    let m = beam(&[l, l], 10, true);
    let t = table(&m, 4, 0.0);
    let s = t.s();
    let rb = t.line(reaction_y(&t, 10));
    let mb = t.line(moment_i(&t, 10)); // i end of member right of B
    let mut e_r: f64 = 0.0;
    let mut e_m: f64 = 0.0;
    for (k, &x) in s.iter().enumerate() {
        let b = if x <= l { x } else { 2.0 * l - x };
        let r_exact = b * (3.0 * l * l - b * b) / (2.0 * l * l * l);
        let m_exact = -b * (l * l - b * b) / (4.0 * l * l);
        e_r = e_r.max((rb[k] - r_exact).abs());
        e_m = e_m.max((-mb[k] - m_exact).abs());
    }
    assert!(e_r < 1e-8, "R_B IL err {e_r}");
    assert!(e_m < 1e-8, "M_B IL err {e_m}");
}

#[test]
fn jtg_d60_lane_load_matches_hand_calculation() {
    let l = 20.0;
    let (qk, pk) = jtg_d60::lane_load(jtg_d60::HighwayClass::I, l);
    assert_eq!((qk, pk), (10.5, 300.0));
    let m = beam(&[l], 20, true);
    let t = table(&m, 1, 0.0);
    let case = MovingCase {
        lanes: vec![&t],
        model: MovingLoadModel::Lane {
            q: qk,
            p: pk,
            p_shear: pk * jtg_d60::PK_SHEAR_FACTOR,
        },
        min_lanes: 1,
        max_lanes: 1,
        lane_factors: vec![1.0],
        multiplier: 1.0,
    };
    let env = case.envelope();
    // Midspan sagging moment = qL²/8 + PL/4 = 525 + 1500 (i-end Mz = −M).
    let c = moment_i(&t, 10);
    assert!((env.min[c] + 2025.0).abs() < 1e-6, "{}", env.min[c]);
    assert!(env.max[c].abs() < 1e-9);
    // Support reaction (shear-type → 1.2 Pk): qL/2 + 1.2·Pk = 105 + 360.
    let r = reaction_y(&t, 0);
    assert!((env.max[r] - 465.0).abs() < 1e-6, "{}", env.max[r]);
    // Midspan shear (member 10 i end Fy): q·(L/2·0.5/2) + 1.2·Pk·0.5
    //  = 26.25 + 180 = 206.25 both signs.
    let v = ResponseComponent::MemberForce {
        member: 10,
        index: 1,
    }
    .index(t.n_nodes);
    assert!((env.max[v] - 206.25).abs() < 1e-6, "{}", env.max[v]);
    assert!((env.min[v] + 206.25).abs() < 1e-6, "{}", env.min[v]);
    // Tracer: concurrent response of the critical moment arrangement
    // reproduces the extreme and its own reactions (equilibrium).
    let arr = case.critical(c, false);
    let conc = case.concurrent(&arr);
    assert!((conc[c] - env.min[c]).abs() < 1e-6);
    let total = conc[reaction_y(&t, 0)] + conc[reaction_y(&t, 20)];
    assert!((total - (qk * l + pk)).abs() < 1e-6, "ΣR {total}");
    // 公路-II级 = 0.75 ×.
    let (q2, p2) = jtg_d60::lane_load(jtg_d60::HighwayClass::II, l);
    assert!((q2 - 7.875).abs() < 1e-12 && (p2 - 225.0).abs() < 1e-12);
    assert_eq!(jtg_d60::lane_load(jtg_d60::HighwayClass::I, 3.0).1, 270.0);
    assert_eq!(jtg_d60::lane_load(jtg_d60::HighwayClass::I, 60.0).1, 360.0);
}

#[test]
fn truck_envelope_matches_brute_force_stepping() {
    let m = beam(&[25.0, 30.0], 10, true);
    let t = table(&m, 3, 0.0);
    let s = t.s();
    let truck = AxleTrain {
        axles: jtg_d60::STANDARD_TRUCK.to_vec(),
    };
    let case = MovingCase {
        lanes: vec![&t],
        model: MovingLoadModel::Vehicle {
            train: truck.clone(),
            dirs: TravelDirection::Both,
        },
        min_lanes: 1,
        max_lanes: 1,
        lane_factors: vec![1.0],
        multiplier: 1.0,
    };
    let env = case.envelope();
    let comps = [
        moment_i(&t, 5),
        moment_i(&t, 10),
        moment_i(&t, 16),
        reaction_y(&t, 10),
        ResponseComponent::MemberForce {
            member: 12,
            index: 1,
        }
        .index(t.n_nodes),
        ResponseComponent::Displacement { node: 5, dof: 1 }.index(t.n_nodes),
    ];
    for &c in &comps {
        let eta = t.line(c);
        let (mut bmax, mut bmin) = (0.0f64, 0.0f64);
        let total = s[s.len() - 1];
        let mut x = -1.0;
        while x <= total + 14.0 {
            for back in [false, true] {
                let v = truck.response(&s, &eta, x, back);
                bmax = bmax.max(v);
                bmin = bmin.min(v);
            }
            x += 0.005;
        }
        let tol = 1e-3 * bmax.abs().max(bmin.abs()).max(1e-12);
        // Exact breakpoint search is never below the stepped maximum and
        // within the stepping resolution above it.
        let eps = 1e-9 * tol.max(1.0);
        assert!(
            env.max[c] >= bmax - eps && env.max[c] - bmax < tol,
            "c {c} max {} vs {bmax}",
            env.max[c]
        );
        assert!(
            env.min[c] <= bmin + eps && bmin - env.min[c] < tol,
            "c {c} min {} vs {bmin}",
            env.min[c]
        );
        println!(
            "component {c}: exact [{:.4}, {:.4}] stepped [{bmin:.4}, {bmax:.4}]",
            env.min[c], env.max[c]
        );
    }
    // Total vehicle weight 550 kN.
    let w: f64 = jtg_d60::STANDARD_TRUCK.iter().map(|a| a.1).sum();
    assert_eq!(w, 550.0);
}

#[test]
fn multi_lane_factors_and_eccentric_torsion() {
    let l = 20.0;
    let m = beam(&[l], 10, true);
    let t1 = table(&m, 1, 0.0);
    let t2 = table(&m, 1, 0.0);
    let (qk, pk) = jtg_d60::lane_load(jtg_d60::HighwayClass::I, l);
    let mk = |min_l, max_l| MovingCase {
        lanes: vec![&t1, &t2],
        model: MovingLoadModel::Lane {
            q: qk,
            p: pk,
            p_shear: 1.2 * pk,
        },
        min_lanes: min_l,
        max_lanes: max_l,
        lane_factors: jtg_d60::LANE_FACTORS.to_vec(),
        multiplier: 1.0,
    };
    let c = moment_i(&t1, 5);
    // One lane ×1.20 = 2430 beats two lanes ×1.00 = 4050? No: 2·2025·1.0 = 4050 > 2430.
    assert!((mk(1, 2).envelope().min[c] + 4050.0).abs() < 1e-6);
    assert!((mk(1, 1).envelope().min[c] + 2430.0).abs() < 1e-6);
    // Eccentric lane: the support torsion equals e × vertical load.
    let mut cant = FrameModel3D::new();
    cant.add_node(0.0, 0.0, 0.0).unwrap();
    cant.add_node(5.0, 0.0, 0.0).unwrap();
    cant.add_member(0, 1, sec(), [0.0, 1.0, 0.0]).unwrap();
    cant.fix_node(0).unwrap();
    let e = 2.5;
    let t = table(&cant, 4, e);
    let rx = ResponseComponent::Reaction { node: 0, dof: 3 }.index(t.n_nodes);
    for (k, v) in t.line(rx).iter().enumerate() {
        // Lane on +Z side, load −Y: M = r × F = (0,0,e) × (0,−1,0) = (e,0,0);
        // reaction Mx = −e.
        assert!((v + e).abs() < 1e-9, "station {k}: {v}");
    }
}

#[test]
fn impact_factor_formula() {
    let mu = jtg_d60::impact_factor;
    assert_eq!(mu(1.0), 0.05);
    assert_eq!(mu(20.0), 0.45);
    assert!((mu(1.5) - (0.1767 * 1.5f64.ln() - 0.0157)).abs() < 1e-15);
    assert!((mu(1.5) - 0.055_946).abs() < 1e-5);
    assert!((mu(5.0) - 0.268_688).abs() < 1e-5);
    assert!((mu(14.0) - 0.450_629).abs() < 1e-5);
    assert_eq!(jtg_d60::longitudinal_factor(100.0), 1.0);
    assert_eq!(jtg_d60::longitudinal_factor(500.0), 0.96);
    assert_eq!(jtg_d60::LANE_FACTORS[0], 1.20);
}

#[test]
fn sturm_check_counts_match() {
    // Diagonal matrix: negatives counted exactly.
    let mut a = section_properties::fea::SparseMatrix::new(4);
    a.add(0, 0, 2.0);
    a.add(1, 1, -1.0);
    a.add(2, 2, -3.0);
    a.add(3, 3, 5.0);
    a.add(0, 1, 0.5);
    a.add(1, 0, 0.5);
    a.compress();
    assert_eq!(negative_pivot_count(&a), 2);
    // Simply supported beam: computed modes pass the check.
    let m = beam(&[20.0], 16, true);
    let mass = MassInput {
        member_line_mass: vec![3.0; m.n_members()],
        consistent: true,
        directions: [true; 3],
        nodal: Vec::new(),
    };
    for n in [1usize, 3, 6] {
        let r = modal_analysis(&m, &mass, n, EigenOptions::default()).unwrap();
        let st = r.sturm.unwrap();
        assert_eq!(st.found, r.omega.len());
        assert!(st.passed(), "n={n}: count {} found {}", st.count, st.found);
    }
    // A shift between ω₂² and ω₃² counts exactly 2 (detects a missed mode).
    let r = modal_analysis(&m, &mass, 6, EigenOptions::default()).unwrap();
    let w = &r.omega;
    let solver = FrameSolver3D::from_model(&m).unwrap();
    let mid = 0.5 * (w[1] * w[1] + w[2] * w[2]);
    assert_eq!(sturm_count(&solver, &mass, mid).unwrap(), 2);
    let above = w[5] * w[5] * 1.01;
    assert!(sturm_count(&solver, &mass, above).unwrap() >= 6);
}

/// 3-span girder: the Sturm check passes and the 6 lowest modes agree
/// with a tight-tolerance 14-mode reference (the app's demo bridge, which
/// does trigger the Sturm retry, is tested in viewport-poc).
#[test]
fn sturm_retry_recovers_missed_modes_on_three_span_girder() {
    let mut m = FrameModel3D::new();
    let mut sup = vec![m.add_node(0.0, 0.0, 0.0).unwrap()];
    let mut x = 0.0;
    let mut last = sup[0];
    let s = FrameSection3D::new(3.45e10, 1.38e10, 6.5, 45.0, 5.2, 9.0).unwrap();
    for span in [30.0, 40.0, 30.0] {
        for k in 1..=(span / 5.0) as usize {
            let id = m.add_node(x + 5.0 * k as f64, 0.0, 0.0).unwrap();
            m.add_member(last, id, s, [0.0, 1.0, 0.0]).unwrap();
            last = id;
        }
        x += span;
        sup.push(last);
    }
    for (i, &n) in sup.iter().enumerate() {
        if i == 1 {
            m.fix_dof(n, Dof3D::Ux, 0.0).unwrap();
        }
        for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx] {
            m.fix_dof(n, d, 0.0).unwrap();
        }
    }
    let mass = MassInput {
        member_line_mass: vec![2500.0 * 6.5; m.n_members()],
        consistent: true,
        directions: [true; 3],
        nodal: Vec::new(),
    };
    let r = modal_analysis(&m, &mass, 6, EigenOptions::default()).unwrap();
    let st = r.sturm.unwrap();
    assert!(st.passed(), "{st:?}");
    let reference = modal_analysis(
        &m,
        &mass,
        14,
        EigenOptions {
            tolerance: 1e-13,
            max_iterations: 3000,
            method: structural_analysis::EigenMethod::Subspace,
            shift: None,
        },
    )
    .unwrap();
    for i in 0..6 {
        assert!(
            (r.frequency[i] - reference.frequency[i]).abs() < 1e-6 * reference.frequency[i],
            "mode {i}: {} vs {}",
            r.frequency[i],
            reference.frequency[i]
        );
    }
    eprintln!("retries {} f = {:?}", st.retries, r.frequency);
}

#[test]
fn jtg_params_defaults_and_overrides() {
    let p = jtg_d60::Params::default();
    assert!(p.validate().is_empty());
    for l0 in [0.0, 5.0, 12.5, 30.0, 49.0, 50.0, 80.0] {
        let (q, pk) = p.lane_load(jtg_d60::HighwayClass::I, l0);
        let code = if l0 <= 5.0 {
            270.0
        } else if l0 >= 50.0 {
            360.0
        } else {
            2.0 * (l0 + 130.0)
        };
        assert_eq!(q, 10.5);
        assert!((pk - code).abs() < 1e-9, "{l0}: {pk} vs {code}");
    }
    let mut u = p.clone();
    u.class_ii_ratio = 0.8;
    u.longitudinal = vec![(100.0, 0.9)];
    u.mu_lo = 0.0;
    assert_eq!(
        u.lane_load(jtg_d60::HighwayClass::II, 60.0),
        (10.5 * 0.8, 360.0 * 0.8)
    );
    assert_eq!(u.longitudinal_factor(120.0), 0.9);
    assert_eq!(u.longitudinal_factor(99.0), 1.0);
    assert_eq!(u.impact_factor(1.0), 0.0);
    u.pk_span_hi = 2.0;
    assert!(!u.validate().is_empty());
}
