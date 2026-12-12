//! Civil NX P10b: backward (dismantling) construction-stage analysis,
//! tensioned / unstressed-length cable installation.

use structural_analysis::stage::{
    ConstructionStage, LoadPacket, StageBoundary, StageResponse, StagedModel,
};
use structural_analysis::{
    Dof3D, EndReleases3D, FrameAnalysisResult3D, FrameMemberLoad, FrameModel3D, FrameSection3D,
};

const E: f64 = 3.45e7; // kN/m²
const EC: f64 = 1.95e8; // cable
const AC: f64 = 0.01;

fn deck() -> FrameSection3D {
    FrameSection3D::new(E, 1.44e7, 1.2, 0.9, 0.35, 0.5).unwrap()
}
fn pylon() -> FrameSection3D {
    FrameSection3D::new(E, 1.44e7, 4.0, 3.0, 3.0, 4.0).unwrap()
}
fn cable() -> FrameSection3D {
    FrameSection3D::new(EC, 7.5e7, AC, 1e-8, 1e-8, 1e-8).unwrap()
}
fn truss() -> EndReleases3D {
    EndReleases3D {
        start_rx: true,
        start_ry: true,
        start_rz: true,
        end_rx: false,
        end_ry: true,
        end_rz: true,
    }
}

/// Single-pylon cantilever: pylon 0→top at x = 0, deck 0 → 10 → 20 → 30,
/// cables top → 10, top → 20, top → 30.
struct Fan {
    base: FrameModel3D,
    deck: Vec<usize>,
    pylon: usize,
    cables: Vec<usize>,
}

fn fan() -> Fan {
    let mut m = FrameModel3D::new();
    let d: Vec<usize> = [0.0, 10.0, 20.0, 30.0]
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0).unwrap())
        .collect();
    let top = m.add_node(0.0, 0.0, 25.0).unwrap();
    let deck: Vec<usize> = d
        .windows(2)
        .map(|w| m.add_member(w[0], w[1], deck(), [0.0, 0.0, 1.0]).unwrap())
        .collect();
    let pylon = m.add_member(d[0], top, pylon(), [1.0, 0.0, 0.0]).unwrap();
    let cables: Vec<usize> = d[1..]
        .iter()
        .map(|&n| {
            let c = m.add_member(top, n, cable(), [0.0, 1.0, 0.0]).unwrap();
            m.set_member_releases(c, truss()).unwrap();
            c
        })
        .collect();
    Fan {
        base: m,
        deck,
        pylon,
        cables,
    }
}

fn boundaries(n: usize) -> Vec<StageBoundary> {
    let mut b: Vec<StageBoundary> = (0..n)
        .map(|node| StageBoundary::Fix {
            node,
            dofs: [false, true, false, true, false, true],
        })
        .collect();
    b.push(StageBoundary::Fix {
        node: 0,
        dofs: [true; 6],
    });
    b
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

/// Erection: CS0 pylon + deck 0; CSk deck k + cable k (tension `t[k]`);
/// CS final SIDL on the whole deck.  Packets: 0..3 deck self weight per
/// segment, 3 SIDL, 4 a small axial load on cable 0 (deferred path).
fn staged(f: &Fan, t: &[f64]) -> StagedModel {
    let nb = f.base.n_nodes();
    let bnd = boundaries(nb);
    let all_b: Vec<usize> = (0..bnd.len()).collect();
    let mut packets: Vec<LoadPacket> = f.deck.iter().map(|&m| udl(&[m], -80.0)).collect();
    packets.push(udl(&f.deck, -30.0));
    packets.push(LoadPacket {
        nodal: vec![],
        member: vec![FrameMemberLoad::UniformAxial {
            member_idx: f.cables[0],
            q_x: -0.5,
        }],
    });
    let mut stages = vec![ConstructionStage {
        name: "CS0".into(),
        duration: 5.0,
        activate_members: vec![(f.pylon, 28.0), (f.deck[0], 28.0)],
        activate_boundaries: all_b,
        activate_loads: vec![0],
        ..Default::default()
    }];
    for k in 0..3 {
        let mut loads = Vec::new();
        if k > 0 {
            loads.push(k);
        }
        if k == 0 {
            loads.push(4);
        }
        stages.push(ConstructionStage {
            name: format!("CS{}", k + 1),
            duration: 5.0,
            activate_members: if k > 0 {
                vec![(f.deck[k], 28.0)]
            } else {
                vec![]
            },
            activate_loads: loads,
            tension_members: vec![(f.cables[k], t[k])],
            ..Default::default()
        });
    }
    stages.push(ConstructionStage {
        name: "CS SIDL".into(),
        duration: 10.0,
        activate_loads: vec![3],
        ..Default::default()
    });
    let mut sm = StagedModel {
        base: f.base.clone(),
        member_law: vec![None; f.base.n_members()],
        boundaries: bnd,
        packets,
        stages,
        cable_members: (0..f.base.n_members())
            .map(|m| f.cables.contains(&m))
            .collect(),
        ..Default::default()
    };
    sm.control.creep = false;
    sm.control.shrinkage = false;
    sm
}

fn final_state(sm: &StagedModel) -> StageResponse {
    sm.analyze().unwrap().steps.last().unwrap().total.clone()
}

fn axial(f: &[f64; 12]) -> f64 {
    0.5 * (f[6] - f[0])
}

fn max_abs_diff(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .fold(0.0f64, |m, (x, y)| m.max((x - y).abs()))
}

fn forces_diff(a: &StageResponse, b: &StageResponse) -> f64 {
    a.f.iter()
        .zip(&b.f)
        .flat_map(|(x, y)| x.iter().zip(y).map(|(p, q)| (p - q).abs()))
        .fold(0.0, f64::max)
}

#[test]
fn tensioned_cable_carries_exactly_its_installation_force() {
    let f = fan();
    let sm = staged(&f, &[900.0, 1200.0, 1500.0]);
    let r = sm.analyze().unwrap();
    // End of CS1 (stage 1): cable 0 is jacked to exactly 900 kN (mean
    // force, its own axial load acting in the same step).
    let s1 = r.steps.iter().rev().find(|s| s.stage == 1).unwrap();
    let l0 = (10.0f64.powi(2) + 25.0f64.powi(2)).sqrt();
    let n = axial(&s1.total.f[f.cables[0]]);
    assert!((n - 900.0).abs() < 1e-9 * 900.0, "N = {n}");
    // Global equilibrium of the final state: vertical reaction = loads.
    let fin = &r.steps.last().unwrap().total;
    let rz: f64 = (0..f.base.n_nodes()).map(|n| fin.r[n * 6 + 2]).sum();
    let w = 80.0 * 30.0 + 30.0 * 30.0;
    let wc = 0.5 * l0 * (25.0 / l0); // vertical part of the axial load
    assert!((rz - (w - wc)).abs() < 1e-6 * w, "ΣRz = {rz}, loads {w}");
}

#[test]
fn backward_of_a_forward_state_recovers_the_tensions_exactly() {
    let f = fan();
    let t = [900.0, 1200.0, 1500.0];
    let sm = staged(&f, &t);
    let target = final_state(&sm);
    let b = sm.analyze_backward(&target).unwrap();
    let inst = b.installation_forces();
    assert_eq!(inst.len(), 3);
    for (k, &(_, m, n)) in inst.iter().enumerate() {
        assert_eq!(m, f.cables[k]);
        assert!((n - t[k]).abs() < 1e-8 * t[k], "cable {k}: {n} vs {}", t[k]);
    }
    let (mf, mr) = b.max_residual();
    assert!(mf < 1e-8 && mr < 1e-8, "residual {mf} {mr}");
    assert!(b.remainder.u.iter().all(|v| v.abs() < 1e-12));
}

/// Completed-structure (one-shot) state: all members, all loads, cables
/// with lack-of-fit strains `eps`.
fn one_shot(f: &Fan, eps: &[f64]) -> StageResponse {
    let mut m = f.base.clone();
    for n in 0..m.n_nodes() {
        for d in [Dof3D::Uy, Dof3D::Rx, Dof3D::Rz] {
            m.fix_dof(n, d, 0.0).unwrap();
        }
    }
    m.fix_node(0).unwrap();
    for &d in &f.deck {
        m.add_uniform_y(d, -80.0 - 30.0).unwrap();
    }
    m.add_uniform_axial(f.cables[0], -0.5).unwrap();
    for (k, &c) in f.cables.iter().enumerate() {
        m.add_thermal_load(c, eps[k], 0.0, 0.0).unwrap();
    }
    let r: FrameAnalysisResult3D = m.solve().unwrap();
    StageResponse {
        u: r.displacements,
        r: r.reactions,
        f: r.member_end_forces,
    }
}

#[test]
fn backward_from_completed_state_then_forward_closes() {
    let f = fan();
    let target = one_shot(&f, &[-4e-4, -5e-4, -6e-4]);
    let sm = staged(&f, &[0.0; 3]);
    let b = sm.analyze_backward(&target).unwrap();
    // Cantilever erection is statically determinate per step: no lock-in.
    let (mf, mr) = b.max_residual();
    assert!(mf < 1e-6 && mr < 1e-6, "residual {mf} {mr}");
    let inst: Vec<f64> = b.installation_forces().iter().map(|x| x.2).collect();
    eprintln!("P10b install {inst:?} residual {mf:e} {mr:e}");
    // Forward with the installation tensions reproduces every member force
    // and reaction of the target.
    let fwd = final_state(&staged(&f, &inst));
    let scale = target
        .f
        .iter()
        .flat_map(|x| x.iter())
        .fold(0.0f64, |a, v| a.max(v.abs()));
    assert!(
        forces_diff(&fwd, &target) < 1e-9 * scale,
        "force closure {}",
        forces_diff(&fwd, &target)
    );
    assert!(max_abs_diff(&fwd.r, &target.r) < 1e-9 * scale);
    eprintln!(
        "P10b closure force {:e} rel {:e}, react {:e}",
        forces_diff(&fwd, &target),
        forces_diff(&fwd, &target) / scale,
        max_abs_diff(&fwd.r, &target.r)
    );
    for (k, &c) in f.cables.iter().enumerate() {
        let (a, t) = (axial(&fwd.f[c]), axial(&target.f[c]));
        eprintln!("P10b cable {k}: final target {t} fwd {a}");
        assert!((a - t).abs() < 1e-9 * t.abs(), "cable {k}: {a} vs {t}");
    }
    // Displacements differ only by the installation offsets of the later
    // nodes (stress-free activation at the undeformed position): the
    // pylon top and deck root, active from CS0, match.
    for n in [0usize, 4] {
        for d in 0..6 {
            assert!(
                (fwd.u[n * 6 + d] - target.u[n * 6 + d]).abs()
                    < 1e-12 + 1e-8 * target.u[n * 6 + d].abs()
            );
        }
    }
    // Camber of the deck tip = its displacement after its installation.
    let camber = b.camber(&sm.node_first_stage());
    eprintln!(
        "P10b camber tip uz {} uz10 {}",
        camber[3 * 6 + 2],
        camber[6 + 2]
    );
    assert!(camber[3 * 6 + 2].abs() > 0.0);
}

#[test]
fn unstressed_length_installation_matches_tension_installation() {
    let f = fan();
    let t = [900.0, 1200.0, 1500.0];
    let sm = staged(&f, &t);
    let fin = final_state(&sm);
    // Unstressed lengths from the final state: L0 = Lfinal − N·L/EA.
    let mut su = sm.clone();
    for (k, &c) in f.cables.iter().enumerate() {
        let l0 = sm.unstressed_length(c, &fin).unwrap();
        eprintln!("P10b L0 cable {k}: {l0:.9} m");
        let st = &mut su.stages[k + 1];
        st.tension_members.clear();
        st.unstressed_members = vec![(c, l0)];
    }
    let fu = final_state(&su);
    let scale = fin
        .f
        .iter()
        .flat_map(|x| x.iter())
        .fold(0.0f64, |a, v| a.max(v.abs()));
    eprintln!(
        "P10b unstressed Δ {:e} rel {:e}",
        forces_diff(&fu, &fin),
        forces_diff(&fu, &fin) / scale
    );
    assert!(
        forces_diff(&fu, &fin) < 1e-6 * scale,
        "Δ = {}",
        forces_diff(&fu, &fin)
    );
    for &c in &f.cables {
        let (a, b) = (axial(&fu.f[c]), axial(&fin.f[c]));
        assert!((a - b).abs() < 1e-6 * b.abs(), "{a} vs {b}");
    }
}

#[test]
fn backward_rejects_unsupported_content() {
    let f = fan();
    let mut sm = staged(&f, &[1.0, 1.0, 1.0]);
    let target = final_state(&sm);
    sm.control.creep = true;
    assert!(sm.analyze_backward(&target).is_err());
    sm.control.creep = false;
    sm.stages[4].deactivate_loads = vec![3];
    assert!(sm.analyze_backward(&target).is_err());
    sm.stages[4].deactivate_loads.clear();
    let bad = StageResponse {
        u: vec![],
        r: vec![],
        f: vec![],
    };
    assert!(sm.analyze_backward(&bad).is_err());
}

#[test]
fn closure_lock_in_is_reported_as_residual() {
    // Fixed–fixed 20 m beam erected as a cantilever, then closed onto the
    // far support: the completed-state moments cannot be reached with
    // stress-free activation — backward reports the locked-in difference.
    let mut m = FrameModel3D::new();
    let n: Vec<usize> = [0.0, 10.0, 20.0]
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0).unwrap())
        .collect();
    let e0 = m.add_member(n[0], n[1], deck(), [0.0, 0.0, 1.0]).unwrap();
    let e1 = m.add_member(n[1], n[2], deck(), [0.0, 0.0, 1.0]).unwrap();
    let mut bnd = boundaries(3);
    bnd.push(StageBoundary::Fix {
        node: 2,
        dofs: [true; 6],
    });
    let sm = StagedModel {
        base: m.clone(),
        member_law: vec![None; 2],
        boundaries: bnd,
        packets: vec![udl(&[e0], -80.0), udl(&[e1], -80.0)],
        stages: vec![
            ConstructionStage {
                name: "CS0".into(),
                duration: 1.0,
                activate_members: vec![(e0, 28.0)],
                activate_boundaries: vec![0, 1, 2, 3],
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "CS1".into(),
                duration: 1.0,
                activate_members: vec![(e1, 28.0)],
                activate_boundaries: vec![4],
                activate_loads: vec![1],
                ..Default::default()
            },
        ],
        control: structural_analysis::stage::StageControl {
            creep: false,
            shrinkage: false,
            auto_steps: 1,
        },
        ..Default::default()
    };
    let mut one = m;
    for k in 0..3 {
        for d in [Dof3D::Uy, Dof3D::Rx, Dof3D::Rz] {
            one.fix_dof(k, d, 0.0).unwrap();
        }
    }
    one.fix_node(0).unwrap();
    one.fix_node(2).unwrap();
    one.add_uniform_y(e0, -80.0).unwrap();
    one.add_uniform_y(e1, -80.0).unwrap();
    let r = one.solve().unwrap();
    let target = StageResponse {
        u: r.displacements,
        r: r.reactions,
        f: r.member_end_forces,
    };
    let b = sm.analyze_backward(&target).unwrap();
    let (mf, mr) = b.max_residual();
    eprintln!("P10b lock-in residual member {mf} reaction {mr}");
    // Fixed–fixed end moment qL²/12 = 2667 vs cantilever 4000: a residual
    // of the order of 1000 kN·m must appear.
    assert!(mf > 100.0 || mr > 100.0);
    // The forward staged state indeed differs from the target.
    let fwd = sm.analyze().unwrap().steps.last().unwrap().total.clone();
    assert!(forces_diff(&fwd, &target) > 100.0);
}

#[test]
fn closure_iteration_matches_cable_forces_with_lock_in() {
    // Fan with the deck tip landing on an abutment bearing activated with
    // the last segment: statically indeterminate erection (lock-in).
    let f = fan();
    let mut sm = staged(&f, &[0.0; 3]);
    sm.boundaries.push(StageBoundary::Fix {
        node: 3,
        dofs: [false, false, true, false, false, false],
    });
    let nb = sm.boundaries.len() - 1;
    sm.stages[3].activate_boundaries.push(nb);
    let mut one = f.base.clone();
    for n in 0..one.n_nodes() {
        for d in [Dof3D::Uy, Dof3D::Rx, Dof3D::Rz] {
            one.fix_dof(n, d, 0.0).unwrap();
        }
    }
    one.fix_node(0).unwrap();
    one.fix_dof(3, Dof3D::Uz, 0.0).unwrap();
    for &d in &f.deck {
        one.add_uniform_y(d, -110.0).unwrap();
    }
    one.add_uniform_axial(f.cables[0], -0.5).unwrap();
    for &c in &f.cables {
        one.add_thermal_load(c, -5e-4, 0.0, 0.0).unwrap();
    }
    let r = one.solve().unwrap();
    let target = StageResponse {
        u: r.displacements,
        r: r.reactions,
        f: r.member_end_forces,
    };
    let b = sm.analyze_backward(&target).unwrap();
    let (mf, mr) = b.max_residual();
    let t_back: Vec<f64> = b.installation_forces().iter().map(|x| x.2).collect();
    let fwd_back = final_state(&staged_with(&sm, &t_back));
    let t = sm.match_cable_forces(&target).unwrap();
    let t: Vec<f64> = t.iter().map(|x| x.2).collect();
    let fwd = final_state(&staged_with(&sm, &t));
    let mut e_back: f64 = 0.0;
    let mut e: f64 = 0.0;
    for &c in &f.cables {
        let tt = axial(&target.f[c]);
        e_back = e_back.max((axial(&fwd_back.f[c]) - tt).abs() / tt.abs());
        e = e.max((axial(&fwd.f[c]) - tt).abs() / tt.abs());
    }
    eprintln!(
        "P10b lock-in fan: residual {mf:.3} / {mr:.3}; backward-only cable error {e_back:.3e}, closure-iterated {e:.3e}; t {t_back:?} → {t:?}"
    );
    assert!(
        mf > 1.0 || mr > 1.0,
        "the bearing closure must lock in forces"
    );
    assert!(e < 1e-9, "cable force closure {e}");
    // Without lock-in the closure iteration reproduces the backward tensions.
    let sm2 = staged(&f, &[0.0; 3]);
    let tgt2 = one_shot(&f, &[-4e-4, -5e-4, -6e-4]);
    let tb: Vec<f64> = sm2
        .analyze_backward(&tgt2)
        .unwrap()
        .installation_forces()
        .iter()
        .map(|x| x.2)
        .collect();
    let tm: Vec<f64> = sm2
        .match_cable_forces(&tgt2)
        .unwrap()
        .iter()
        .map(|x| x.2)
        .collect();
    for (a, b) in tb.iter().zip(&tm) {
        assert!((a - b).abs() < 1e-8 * a.abs().max(1.0), "{a} vs {b}");
    }
}

fn staged_with(sm: &StagedModel, t: &[f64]) -> StagedModel {
    let mut s = sm.clone();
    let mut k = 0;
    for st in &mut s.stages {
        for p in &mut st.tension_members {
            p.1 = t[k];
            k += 1;
        }
    }
    s
}

// ---------------------------------------------------------------------------
// P10c: closure solve — installation-force bounds, closure adjustments.
// ---------------------------------------------------------------------------

use structural_analysis::stage::{ClosureAdjustment, ClosureSolveOptions};

/// Two cantilevers fixed at x = 0 and x = 22 (tips at 10 / 12) closed by a
/// 2 m segment in CS1; q on everything.  Returns (staged, target, members).
fn twin_cantilevers(q: f64) -> (StagedModel, StageResponse, Vec<usize>) {
    let mut m = FrameModel3D::new();
    let n: Vec<usize> = [0.0, 10.0, 12.0, 22.0]
        .iter()
        .map(|&x| m.add_node(x, 0.0, 0.0).unwrap())
        .collect();
    let e0 = m.add_member(n[0], n[1], deck(), [0.0, 0.0, 1.0]).unwrap();
    let e1 = m.add_member(n[2], n[3], deck(), [0.0, 0.0, 1.0]).unwrap();
    let ec = m.add_member(n[1], n[2], deck(), [0.0, 0.0, 1.0]).unwrap();
    let mut bnd = boundaries(4);
    bnd.push(StageBoundary::Fix {
        node: 3,
        dofs: [true; 6],
    });
    let sm = StagedModel {
        base: m.clone(),
        member_law: vec![None; 3],
        boundaries: bnd,
        packets: vec![udl(&[e0, e1], q), udl(&[ec], q)],
        stages: vec![
            ConstructionStage {
                name: "CS0 cantilevers".into(),
                duration: 1.0,
                activate_members: vec![(e0, 28.0), (e1, 28.0)],
                activate_boundaries: vec![0, 1, 2, 3, 4, 5],
                activate_loads: vec![0],
                ..Default::default()
            },
            ConstructionStage {
                name: "CS1 closure".into(),
                duration: 1.0,
                activate_members: vec![(ec, 28.0)],
                activate_loads: vec![1],
                ..Default::default()
            },
        ],
        control: structural_analysis::stage::StageControl {
            creep: false,
            shrinkage: false,
            auto_steps: 1,
        },
        ..Default::default()
    };
    let mut one = m;
    for k in 0..4 {
        for d in [Dof3D::Uy, Dof3D::Rx, Dof3D::Rz] {
            one.fix_dof(k, d, 0.0).unwrap();
        }
    }
    one.fix_node(0).unwrap();
    one.fix_node(3).unwrap();
    for e in [e0, e1, ec] {
        one.add_uniform_y(e, q).unwrap();
    }
    let r = one.solve().unwrap();
    let target = StageResponse {
        u: r.displacements,
        r: r.reactions,
        f: r.member_end_forces,
    };
    (sm, target, vec![e0, e1, ec])
}

#[test]
fn closure_sites_find_the_closure_segment() {
    let (sm, _, mem) = twin_cantilevers(-80.0);
    let s = sm.closure_sites();
    assert_eq!(s.len(), 1);
    assert_eq!(s[0].stage, 1);
    assert_eq!(s[0].tips, vec![1, 2]);
    assert_eq!(s[0].members, vec![mem[2]]);
    // The fan (no closure, only a growing cantilever) has none.
    assert!(staged(&fan(), &[0.0; 3]).closure_sites().is_empty());
}

#[test]
fn closure_vertical_force_cancels_the_lock_in_hand_check() {
    // Hand check (Euler–Bernoulli or Timoshenko, symmetric): the lock-in is
    // a constant moment X = (q·L³/6)/a with L = 10 (loaded cantilever),
    // a = 11 (fixed end to the cut at midspan): 80·1000/6/11 = 1212.12.  A
    // vertical tip force V applied before closure and removed after it
    // locks in V·(L²/2)/a, so V = −q·L/3 = 266.67 against the load
    // direction cancels it exactly.
    let q = -80.0;
    let (sm, target, mem) = twin_cantilevers(q);
    let fwd = final_state(&sm);
    let lock = forces_diff(&fwd, &target);
    assert!(
        (lock - 80.0 * 1000.0 / 6.0 / 11.0).abs() < 1e-6 * lock,
        "lock-in {lock}"
    );
    // Unit load in the direction of q at both tips: the load direction of
    // `UniformY` here is global Z (bending in XZ, Uy restrained).
    let dir = if target.r[2] > 0.0 { -1.0 } else { 1.0 }; // reaction opposes the load
    let unit = LoadPacket {
        nodal: vec![
            (1, [0.0, 0.0, dir, 0.0, 0.0, 0.0]),
            (2, [0.0, 0.0, dir, 0.0, 0.0, 0.0]),
        ],
        member: vec![],
    };
    let opts = ClosureSolveOptions {
        adjustments: vec![ClosureAdjustment {
            name: "V".into(),
            apply_stage: 0,
            remove_stage: 1,
            load: unit,
            lower: None,
        }],
        w_cable: 1.0,
        w_member: 1.0,
        w_reaction: 1.0,
        members: mem.clone(),
        upper: vec![],
    };
    let sol = sm.solve_closure(&target, &opts).unwrap();
    let v = sol.factors[0];
    eprintln!(
        "P10c twin cantilevers: lock-in {lock:.4} kN·m, V = {v:.6} kN (hand −qL/3 = {:.6})",
        -80.0 * 10.0 / 3.0
    );
    assert!((v + 80.0 * 10.0 / 3.0).abs() < 1e-6 * 266.67, "V = {v}");
    let after = final_state(&sm.with_closure_adjustments(&opts.adjustments, &sol.factors));
    let d = forces_diff(&after, &target);
    assert!(d < 1e-6 * lock, "residual after {d}");
    // A downward-only counterweight (lower bound 0) cannot help here: the
    // bound is active and the lock-in stays.
    let mut o2 = opts.clone();
    o2.adjustments[0].lower = Some(0.0);
    let s2 = sm.solve_closure(&target, &o2).unwrap();
    assert_eq!(s2.active_lower, vec![0]);
    assert!(s2.factors[0].abs() < 1e-9);
}

#[test]
fn closure_solve_with_install_force_bounds() {
    let f = fan();
    let sm = staged(&f, &[0.0; 3]);
    let target = one_shot(&f, &[-4e-4, -5e-4, -6e-4]);
    let free = sm
        .solve_closure(&target, &ClosureSolveOptions::default())
        .unwrap();
    let exact: Vec<f64> = sm
        .match_cable_forces(&target)
        .unwrap()
        .iter()
        .map(|x| x.2)
        .collect();
    for (a, b) in free.tensions.iter().zip(&exact) {
        assert!((a.2 - b).abs() < 1e-9 * b.abs(), "{} vs {b}", a.2);
    }
    assert!(free.well_conditioned && free.active_upper.is_empty());
    // Loose bounds change nothing; a bound below the exact tension of the
    // second cable becomes active and the other two are the least-squares
    // optimum with t₂ fixed (checked against an independent 2×2 normal
    // solve built from forward runs).
    let loose = sm
        .solve_closure(
            &target,
            &ClosureSolveOptions {
                upper: vec![Some(1e9); 3],
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(loose.tensions, free.tensions);
    let u = 0.8 * exact[1];
    let sol = sm
        .solve_closure(
            &target,
            &ClosureSolveOptions {
                upper: vec![None, Some(u), None],
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(sol.active_upper, vec![1]);
    assert!((sol.tensions[1].2 - u).abs() < 1e-7 * u);
    let nf = |t: &[f64]| -> Vec<f64> {
        let s = final_state(&staged_with(&sm, t));
        f.cables.iter().map(|&c| axial(&s.f[c])).collect()
    };
    let tc: Vec<f64> = f.cables.iter().map(|&c| axial(&target.f[c])).collect();
    let sc = tc.iter().fold(1.0f64, |a, v| a.max(v.abs()));
    let base = nf(&[0.0, u, 0.0]);
    let g0: Vec<f64> = nf(&[1.0, u, 0.0])
        .iter()
        .zip(&base)
        .map(|(a, b)| (a - b) / sc)
        .collect();
    let g2: Vec<f64> = nf(&[0.0, u, 1.0])
        .iter()
        .zip(&base)
        .map(|(a, b)| (a - b) / sc)
        .collect();
    let r: Vec<f64> = tc.iter().zip(&base).map(|(a, b)| (a - b) / sc).collect();
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let (a11, a12, a22, b1, b2) = (
        dot(&g0, &g0),
        dot(&g0, &g2),
        dot(&g2, &g2),
        dot(&g0, &r),
        dot(&g2, &r),
    );
    let det = a11 * a22 - a12 * a12;
    let (x0, x2) = ((b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det);
    eprintln!(
        "P10c bounds: exact {exact:?}; bound {u:.3} on cable 2 → {:?}; independent 2×2 ({x0:.6}, {x2:.6})",
        sol.tensions.iter().map(|x| x.2).collect::<Vec<_>>()
    );
    assert!((sol.tensions[0].2 - x0).abs() < 1e-6 * x0.abs().max(1.0));
    assert!((sol.tensions[2].2 - x2).abs() < 1e-6 * x2.abs().max(1.0));
}
