//! Civil NX P8: construction-stage analysis (incremental erection, creep by
//! the step-by-step method, shrinkage, support release, member removal).

use std::sync::Arc;

use structural_analysis::stage::{
    ConstructionStage, LoadPacket, StageBoundary, StageControl, StageSource, StageTendon,
    StagedModel, TendonSpan, TimeDependentLaw, tendon_packet,
};
use structural_analysis::{FrameMemberLoad, FrameModel3D, FrameSection3D};

const E: f64 = 3.45e7; // kN/m²
const G: f64 = 1.44e7;
const Q: f64 = -10.0; // kN/m (global −Z)

fn sec() -> FrameSection3D {
    FrameSection3D::new(E, G, 1.2, 0.9, 0.35, 0.5).unwrap()
}

/// Dischinger-type law (rate of creep): φ(t, τ) = Φ(t) − Φ(τ), constant E.
#[derive(Debug)]
struct Dischinger {
    phi_inf: f64,
    days: f64,
    sh_inf: f64,
}

impl Dischinger {
    fn big_phi(&self, t: f64) -> f64 {
        self.phi_inf * (1.0 - (-t / self.days).exp())
    }
}

impl TimeDependentLaw for Dischinger {
    fn creep(&self, t: f64, t0: f64) -> f64 {
        self.big_phi(t) - self.big_phi(t0)
    }
    fn shrinkage(&self, t: f64) -> f64 {
        self.sh_inf * (1.0 - (-t / self.days).exp())
    }
    fn modulus_ratio(&self, _t: f64) -> f64 {
        1.0
    }
}

/// Members along X from `xs`, planar in X–Z (local y = global Z).
fn chain(m: &mut FrameModel3D, xs: &[f64], s: FrameSection3D) -> (Vec<usize>, Vec<usize>) {
    let nodes: Vec<usize> = xs
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0).unwrap())
        .collect();
    let mems = nodes
        .windows(2)
        .map(|w| m.add_member(w[0], w[1], s, [0.0, 0.0, 1.0]).unwrap())
        .collect();
    (nodes, mems)
}

fn lin(a: f64, b: f64, n: usize) -> Vec<f64> {
    (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).collect()
}

/// Out-of-plane restraint (Uy, Rx, Rz) of every node.
fn planar(n_nodes: usize) -> Vec<StageBoundary> {
    (0..n_nodes)
        .map(|n| StageBoundary::Fix {
            node: n,
            dofs: [false, true, false, true, false, true],
        })
        .collect()
}

fn fix(node: usize, ux: bool, uz: bool, ry: bool) -> StageBoundary {
    StageBoundary::Fix {
        node,
        dofs: [ux, false, uz, false, ry, false],
    }
}

fn udl(mems: &[usize], q: f64) -> LoadPacket {
    LoadPacket {
        nodal: vec![],
        member: mems
            .iter()
            .map(|&m| FrameMemberLoad::UniformY {
                member_idx: m,
                q_y: q,
            })
            .collect(),
    }
}

/// Mean bending moment conjugate m_z at node j of member (= −Mz_j sign
/// convention free): |Mz| at the j end.
fn mz_j(f: &[f64; 12]) -> f64 {
    f[11]
}

#[test]
fn staged_cantilever_matches_superposition() {
    let mut base = FrameModel3D::new();
    let (nodes, mems) = chain(&mut base, &lin(0.0, 10.0, 4), sec());
    let n = nodes.len();
    let mut bnd = planar(n);
    bnd.push(fix(0, true, true, true));
    let all_b: Vec<usize> = (0..bnd.len()).collect();
    let sm = StagedModel {
        member_law: vec![None; mems.len()],
        boundaries: bnd,
        packets: vec![udl(&mems[..2], Q), udl(&mems[2..], Q)],
        stages: vec![
            ConstructionStage {
                name: "CS1".into(),
                duration: 10.0,
                activate_members: vec![(mems[0], 7.0), (mems[1], 7.0)],
                activate_boundaries: all_b,
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "CS2".into(),
                duration: 10.0,
                activate_members: vec![(mems[2], 7.0), (mems[3], 7.0)],
                activate_loads: vec![1],
                ..Default::default()
            },
        ],
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let fin = r.stage_total(1).unwrap();
    // Root moment: determinate, q·L²/2 = 500 kN·m (|My| at the i end).
    let root = r.to_result(fin).member_end_forces[mems[0]];
    assert!((root[5].abs() - 500.0).abs() < 1e-6, "root {:?}", root);
    // Node at 5 m: stage 1 (5 m cantilever, q) + stage 2 (10 m cantilever,
    // q on [5, 10]); node at 10 m only moves in stage 2.
    let ei = E * 0.35;
    let d1 = Q * 5f64.powi(4) / (8.0 * ei);
    // Unit-load method for q on [a, L] (a = 5, L = 10), deflection at x0.
    let defl = |x0: f64| {
        let (a, l) = (5.0, 10.0);
        let m = |x: f64| {
            if x < a {
                Q * (l - a) * ((l + a) / 2.0 - x)
            } else {
                Q * (l - x).powi(2) / 2.0
            }
        };
        let nseg = 20000;
        let h = x0 / nseg as f64;
        (0..nseg)
            .map(|k| {
                let x = (k as f64 + 0.5) * h;
                m(x) * (x0 - x) * h
            })
            .sum::<f64>()
            / ei
    };
    let u5 = fin.u[nodes[2] * 6 + 2];
    let u10 = fin.u[nodes[4] * 6 + 2];
    assert!(
        (u5 - (d1 + defl(5.0))).abs() < 1e-6 * u5.abs(),
        "{u5} vs {}",
        d1 + defl(5.0)
    );
    assert!(
        (u10 - defl(10.0)).abs() < 1e-6 * u10.abs(),
        "{u10} vs {}",
        defl(10.0)
    );
    // Stage 1 end: node at 10 m not yet active → 0.
    let s1 = r.stage_total(0).unwrap();
    assert_eq!(s1.u[nodes[4] * 6 + 2], 0.0);
    // Everything came from loads.
    let e = &r.stage_ends[1];
    assert_eq!(e.by_source[StageSource::Load as usize], *fin);
}

fn ss_beam(nel: usize) -> (FrameModel3D, Vec<usize>, Vec<usize>, Vec<StageBoundary>) {
    let mut base = FrameModel3D::new();
    let (nodes, mems) = chain(&mut base, &lin(0.0, 20.0, nel), sec());
    let mut bnd = planar(nodes.len());
    bnd.push(fix(nodes[0], true, true, false));
    bnd.push(fix(nodes[nel], false, true, false));
    (base, nodes, mems, bnd)
}

#[test]
fn creep_of_determinate_beam_is_one_plus_phi() {
    let (base, nodes, mems, bnd) = ss_beam(20);
    let law = Dischinger {
        phi_inf: 2.0,
        days: 300.0,
        sh_inf: 0.0,
    };
    let dphi = law.creep(1010.0, 10.0);
    let sm = StagedModel {
        laws: vec![Arc::new(law)],
        member_law: vec![Some(0); mems.len()],
        control: StageControl {
            creep: true,
            shrinkage: false,
            auto_steps: 10,
        },
        packets: vec![udl(&mems, Q)],
        stages: vec![ConstructionStage {
            name: "CS1".into(),
            duration: 1000.0,
            activate_members: mems.iter().map(|&m| (m, 10.0)).collect(),
            activate_boundaries: (0..bnd.len()).collect(),
            activate_loads: vec![0],
            ..Default::default()
        }],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let mid = nodes[10] * 6 + 2;
    let d0 = r.steps[0].total.u[mid];
    let exact0 = 5.0 * Q * 20f64.powi(4) / (384.0 * E * 0.35);
    assert!((d0 - exact0).abs() < 1e-9 * exact0.abs());
    let dt = r.steps.last().unwrap().total.u[mid];
    let ratio = dt / d0;
    eprintln!("creep ratio {ratio} vs 1+Δφ = {}", 1.0 + dphi);
    assert!(
        (ratio - (1.0 + dphi)).abs() < 2e-3 * (1.0 + dphi),
        "{ratio}"
    );
    // No redistribution in a determinate beam.
    let e = &r.stage_ends[0];
    let cr = &e.by_source[StageSource::Creep as usize];
    assert!(
        cr.f.iter().flatten().all(|v| v.abs() < 1e-6),
        "creep forces {:?}",
        cr.f[10]
    );
    assert!(cr.u[mid] / d0 > 0.0);
}

#[test]
fn shrinkage_shortens_free_beam_without_forces() {
    let (base, nodes, mems, bnd) = ss_beam(4);
    let law = Dischinger {
        phi_inf: 2.0,
        days: 100.0,
        sh_inf: 3e-4,
    };
    let esh = law.shrinkage(507.0) - law.shrinkage(7.0);
    let sm = StagedModel {
        laws: vec![Arc::new(law)],
        member_law: vec![Some(0); mems.len()],
        packets: vec![],
        stages: vec![ConstructionStage {
            name: "CS1".into(),
            duration: 500.0,
            activate_members: mems.iter().map(|&m| (m, 7.0)).collect(),
            activate_boundaries: (0..bnd.len()).collect(),
            ..Default::default()
        }],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let fin = &r.steps.last().unwrap().total;
    let ux = fin.u[nodes[4] * 6];
    assert!((ux + esh * 20.0).abs() < 1e-9, "{ux} vs {}", -esh * 20.0);
    assert!(fin.f.iter().flatten().all(|v| v.abs() < 1e-6));
}

#[test]
fn temporary_support_release_gives_simple_span_moment() {
    let (base, nodes, mems, mut bnd) = ss_beam(8);
    bnd.push(fix(nodes[4], false, true, false));
    let tmp = bnd.len() - 1;
    let sm = StagedModel {
        member_law: vec![None; mems.len()],
        packets: vec![udl(&mems, Q)],
        stages: vec![
            ConstructionStage {
                name: "CS1".into(),
                duration: 0.0,
                activate_members: mems.iter().map(|&m| (m, 7.0)).collect(),
                activate_boundaries: (0..bnd.len()).collect(),
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "CS2".into(),
                duration: 0.0,
                deactivate_boundaries: vec![tmp],
                ..Default::default()
            },
        ],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    // Stage 1: two-span continuous, M over the prop = qL²/8 (L = 10).
    let s1 = r.stage_total(0).unwrap();
    assert!((mz_j(&s1.f[mems[3]]).abs() - 125.0).abs() < 1e-6);
    // Stage 2: simple span 20 m, midspan moment qL²/8 = 500, prop reaction 0.
    let s2 = r.stage_total(1).unwrap();
    assert!(
        (mz_j(&s2.f[mems[3]]).abs() - 500.0).abs() < 1e-6,
        "{:?}",
        s2.f[mems[3]]
    );
    assert!(s2.r[nodes[4] * 6 + 2].abs() < 1e-9);
    let ex = &r.stage_ends[1].by_source[StageSource::Erection as usize];
    assert!(ex.f[mems[3]][11].abs() > 1.0);
}

#[test]
fn member_removal_releases_its_forces() {
    // A beam propped by a vertical strut, strut removed in stage 2.
    let (mut base, nodes, mems, mut bnd) = ss_beam(4);
    let bot = base.add_node(10.0, 0.0, -3.0).unwrap();
    let strut = base
        .add_member(bot, nodes[2], sec(), [1.0, 0.0, 0.0])
        .unwrap();
    bnd.push(StageBoundary::Fix {
        node: bot,
        dofs: [true; 6],
    });
    let mut all = mems.clone();
    all.push(strut);
    let sm = StagedModel {
        member_law: vec![None; all.len()],
        packets: vec![udl(&mems, Q)],
        stages: vec![
            ConstructionStage {
                name: "CS1".into(),
                activate_members: all.iter().map(|&m| (m, 7.0)).collect(),
                activate_boundaries: (0..bnd.len()).collect(),
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "CS2".into(),
                deactivate_members: vec![strut],
                ..Default::default()
            },
        ],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let s2 = r.stage_total(1).unwrap();
    // Simple span again: midspan moment 500, both end reactions qL/2 = 100.
    assert!(
        (mz_j(&s2.f[mems[1]]).abs() - 500.0).abs() < 1e-6,
        "{:?}",
        s2.f[mems[1]]
    );
    assert!((s2.r[nodes[0] * 6 + 2] - 100.0).abs() < 1e-6);
    assert!(s2.f[strut].iter().all(|v| *v == 0.0));
}

#[test]
fn creep_redistribution_after_continuity_matches_dischinger() {
    // Two simply supported 20 m spans (10 elements each), made continuous by
    // a short stiff closure at t0 = 28 d; the prop of span B's left end is
    // removed at the same time.  Dischinger (rate-of-creep law, constant
    // E): M_sup(t) = M_cont · (1 − e^{−Δφ}).
    let law = Dischinger {
        phi_inf: 2.0,
        days: 200.0,
        sh_inf: 0.0,
    };
    let gap = 0.002;
    let mut base = FrameModel3D::new();
    let (na, ma) = chain(&mut base, &lin(0.0, 20.0, 10), sec());
    let (nb, mb) = chain(&mut base, &lin(20.0 + gap, 40.0 + gap, 10), sec());
    let stiff = FrameSection3D::new(E, G, 120.0, 90.0, 35.0, 50.0).unwrap();
    let closure = base
        .add_member(na[10], nb[0], stiff, [0.0, 0.0, 1.0])
        .unwrap();
    let mut bnd = planar(base.n_nodes());
    bnd.push(fix(na[0], true, true, false));
    bnd.push(fix(na[10], false, true, false));
    bnd.push(StageBoundary::Fix {
        node: nb[0],
        dofs: [true, false, true, false, false, false],
    });
    let prop_b = bnd.len() - 1;
    bnd.push(fix(nb[10], false, true, false));
    let spans: Vec<usize> = ma.iter().chain(&mb).copied().collect();
    let mut law_of = vec![Some(0); base.n_members()];
    law_of[closure] = None;
    let t_end = 10_000.0;
    let dphi = law.creep(28.0 + t_end, 28.0);
    let sm = StagedModel {
        laws: vec![Arc::new(law)],
        member_law: law_of,
        packets: vec![udl(&spans, Q)],
        control: StageControl {
            creep: true,
            shrinkage: false,
            auto_steps: 48,
        },
        stages: vec![
            ConstructionStage {
                name: "Spans".into(),
                duration: 0.0,
                activate_members: spans.iter().map(|&m| (m, 28.0)).collect(),
                activate_boundaries: (0..bnd.len()).collect(),
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "Continuity".into(),
                duration: t_end,
                activate_members: vec![(closure, 28.0)],
                deactivate_boundaries: vec![prop_b],
                ..Default::default()
            },
        ],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let fin = r.stage_total(1).unwrap();
    let m_sup = fin.f[closure][5].abs();
    let m_cont = 10.0 * 20f64.powi(2) / 8.0;
    let exact = m_cont * (1.0 - (-dphi).exp());
    eprintln!("support moment {m_sup:.3} vs Dischinger {exact:.3} (Δφ = {dphi:.4})");
    assert!((m_sup - exact).abs() < 0.005 * exact, "{m_sup} vs {exact}");
    // Right after closure: no moment yet.
    let first = r.steps.iter().find(|s| s.stage == 1).unwrap();
    assert!(first.total.f[closure][5].abs() < 0.01 * m_cont);
    // The redistribution is a creep effect.
    let cr = &r.stage_ends[1].by_source[StageSource::Creep as usize];
    assert!((cr.f[closure][5].abs() - m_sup).abs() < 0.02 * m_sup);
}

#[test]
fn tendon_force_fraction_interpolates() {
    let t = StageTendon {
        loads: LoadPacket::default(),
        remaining: vec![(10.0, 0.9), (100.0, 0.8)],
        ..Default::default()
    };
    assert_eq!(t.fraction(0.0), 1.0);
    assert!((t.fraction(5.0) - 0.95).abs() < 1e-12);
    assert!((t.fraction(55.0) - 0.85).abs() < 1e-12);
    assert_eq!(t.fraction(1e4), 0.8);
}

#[test]
fn validation_errors() {
    let (base, _n, mems, bnd) = ss_beam(2);
    let mut sm = StagedModel {
        member_law: vec![None; mems.len()],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    assert!(sm.validate().is_err()); // no stage
    sm.stages.push(ConstructionStage {
        name: "x".into(),
        activate_members: vec![(0, 0.0)],
        ..Default::default()
    });
    assert!(sm.validate().is_err()); // age 0
    sm.stages[0].activate_members = vec![(0, 5.0)];
    sm.stages[0].extra_steps = vec![3.0]; // beyond duration 0
    assert!(sm.validate().is_err());
}

#[test]
fn parabolic_tendon_equivalent_load_is_8pe_over_l2() {
    use structural_analysis::stage::{TendonSpan, tendon_packet};
    // One 20 m member, P = 2000 kN, e = 0 at the ends, −0.5 m at midspan
    // (local y = global Z here).
    let mut base = FrameModel3D::new();
    let (_n, m) = chain(&mut base, &lin(0.0, 20.0, 1), sec());
    let p = 2000.0;
    let pk = tendon_packet(
        &base,
        &[TendonSpan {
            member: m[0],
            dir: 1,
            e: [0.0, -0.5, 0.0],
            p: [p, p],
        }],
    )
    .unwrap();
    let w = 8.0 * p * 0.5 / 400.0; // 20 kN/m upward
    match pk.member[..] {
        [FrameMemberLoad::LinearY { q_i, q_j, .. }] => {
            assert!(
                (q_i - w).abs() < 1e-9 && (q_j - w).abs() < 1e-9,
                "{q_i} {q_j}"
            );
        }
        ref other => panic!("{other:?}"),
    }
    // Anchor forces: ±P along X and the vertical P·e' = ∓P·4f/L = ∓200 kN.
    let (ni, fi) = pk.nodal[0];
    let (_nj, fj) = pk.nodal[1];
    assert_eq!(ni, 0);
    assert!((fi[0] - p).abs() < 1e-9 && (fj[0] + p).abs() < 1e-9);
    assert!(
        (fi[2] + 200.0).abs() < 1e-9 && (fj[2] + 200.0).abs() < 1e-9,
        "{fi:?} {fj:?}"
    );
    // Self-equilibrated: ΣFz = 20·20 − 200 − 200 = 0.
    assert!((w * 20.0 + fi[2] + fj[2]).abs() < 1e-9);
}

#[test]
fn tendon_packet_is_self_equilibrated_with_friction_and_eccentric_ends() {
    use structural_analysis::stage::{TendonSpan, tendon_packet};
    let mut base = FrameModel3D::new();
    let (nodes, m) = chain(&mut base, &lin(0.0, 30.0, 3), sec());
    // Eccentric anchors (0.3 m above), sagging to −0.6, varying force.
    let path = [
        TendonSpan {
            member: m[0],
            dir: 1,
            e: [0.3, -0.2, -0.5],
            p: [3000.0, 2900.0],
        },
        TendonSpan {
            member: m[1],
            dir: 1,
            e: [-0.5, -0.6, -0.5],
            p: [2900.0, 2800.0],
        },
        TendonSpan {
            member: m[2],
            dir: 1,
            e: [-0.5, -0.2, 0.3],
            p: [2800.0, 2700.0],
        },
    ];
    let pk = tendon_packet(&base, &path).unwrap();
    // Sum of forces (X, Z) and moment about Y at the origin.
    let (mut fx, mut fz, mut my) = (0.0, 0.0, 0.0);
    let xs = lin(0.0, 30.0, 3);
    for (n, f) in &pk.nodal {
        let x = xs[nodes.iter().position(|k| k == n).unwrap()];
        fx += f[0];
        fz += f[2];
        // M_Y = z·Fx − x·Fz (z = 0 on the axis).
        my += f[4] - x * f[2];
    }
    for l in &pk.member {
        let i = l.member_idx();
        let x0 = xs[i];
        match *l {
            FrameMemberLoad::UniformAxial { q_x, .. } => fx += q_x * 10.0,
            FrameMemberLoad::LinearY { q_i, q_j, .. } => {
                let r = (q_i + q_j) / 2.0 * 10.0;
                let xc = x0 + 10.0 * (q_i + 2.0 * q_j) / (3.0 * (q_i + q_j));
                fz += r;
                my -= xc * r;
            }
            ref o => panic!("{o:?}"),
        }
    }
    assert!(
        fx.abs() < 1e-6 && fz.abs() < 1e-6 && my.abs() < 1e-5,
        "{fx} {fz} {my}"
    );
    // Applied to a simply supported beam: reactions vanish (internal load).
    let mut bnd = planar(nodes.len());
    bnd.push(fix(nodes[0], true, true, false));
    bnd.push(fix(nodes[3], false, true, false));
    let sm = StagedModel {
        member_law: vec![None; m.len()],
        tendons: vec![StageTendon {
            loads: pk,
            remaining: vec![],
            ..Default::default()
        }],
        stages: vec![ConstructionStage {
            name: "PS".into(),
            activate_members: m.iter().map(|&k| (k, 7.0)).collect(),
            activate_boundaries: (0..bnd.len()).collect(),
            activate_tendons: vec![0],
            ..Default::default()
        }],
        boundaries: bnd,
        base,
        ..Default::default()
    };
    let r = sm.analyze().unwrap();
    let t = r.stage_total(0).unwrap();
    for n in [nodes[0], nodes[3]] {
        for d in [0, 2] {
            assert!(
                t.r[n * 6 + d].abs() < 1e-6,
                "reaction {n}/{d} = {}",
                t.r[n * 6 + d]
            );
        }
    }
    // Concrete axial force = −P at each member (determinate).
    let f = r.to_result(t).member_end_forces;
    assert!((f[m[1]][0] - 2900.0).abs() < 1e-6, "{:?}", f[m[1]]);
    // Moment at midspan = −P·e (primary only, determinate): P = 2850 at the
    // middle of member 1? use the i end of member 1: M = P·e = 2900·(−0.5).
    assert!(
        (f[m[1]][5].abs() - 2900.0 * 0.5).abs() < 1e-6,
        "{:?}",
        f[m[1]]
    );
}

#[test]
fn tendon_span_remaining_fractions_act_per_span() {
    // F4: per-span remaining curves scale each span packet
    // independently in the time steps.
    let build = |span_mode: bool| {
        let mut base = FrameModel3D::new();
        let (nodes, m) = chain(&mut base, &lin(0.0, 20.0, 2), sec());
        let path: Vec<TendonSpan> = (0..2)
            .map(|i| TendonSpan {
                member: m[i],
                dir: 1,
                e: [-0.4, -0.5, -0.4],
                p: [2000.0, 2000.0],
            })
            .collect();
        let pk = tendon_packet(&base, &path).unwrap();
        let (span_loads, span_remaining) = if span_mode {
            (
                path.iter()
                    .map(|sp| tendon_packet(&base, std::slice::from_ref(sp)).unwrap())
                    .collect(),
                vec![vec![(100.0, 0.5)], vec![(100.0, 0.9)]],
            )
        } else {
            (Vec::new(), Vec::new())
        };
        let mut bnd = planar(nodes.len());
        bnd.push(fix(nodes[0], true, true, false));
        bnd.push(fix(nodes[2], false, true, false));
        let sm = StagedModel {
            member_law: vec![None; m.len()],
            tendons: vec![StageTendon {
                loads: pk,
                remaining: vec![(100.0, 0.7)],
                span_loads,
                span_remaining,
            }],
            stages: vec![ConstructionStage {
                name: "PS".into(),
                duration: 100.0,
                activate_members: m.iter().map(|&k| (k, 7.0)).collect(),
                activate_boundaries: (0..bnd.len()).collect(),
                activate_tendons: vec![0],
                ..Default::default()
            }],
            boundaries: bnd,
            base,
            ..Default::default()
        };
        let r = sm.analyze().unwrap();
        let t = r.stage_total(0).unwrap().clone();
        r.to_result(&t).member_end_forces
    };
    let uniform = build(false);
    let spanned = build(true);
    // Axial force in member 0 follows its span fraction (0.5 vs 0.7).
    assert!(
        (spanned[0][0] - 1000.0).abs() < 1.0,
        "span0 axial {}",
        spanned[0][0]
    );
    assert!(
        (uniform[0][0] - 1400.0).abs() < 1.0,
        "uniform axial {}",
        uniform[0][0]
    );
    assert!(
        (spanned[1][0] - 1800.0).abs() < 1.0,
        "span1 {}",
        spanned[1][0]
    );
}
