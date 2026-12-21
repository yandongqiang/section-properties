//! B1b soil-spring (m-method) tests: kh hand calc, cantilever
//! pile deflection sanity (equilibrium + mesh convergence),
//! multi-chain / validation, reference upkeep and persistence.

use super::*;
use crate::app_state::{SolverBackend, compute_analysis};
use crate::boundary::{BoundaryData, NodeAxes, SoilSpringDef, SpringKind};
use crate::edit_model::{
    ComboTerm, CopyOptions, EditSelection, MemberId, NodalLoadSpec, NodeId, NumberingOrder,
    SupportSpec, TransformMode, TransformSpec,
};

fn add_def(m: &mut EditModel, members: Vec<u32>) -> u32 {
    let mut id = 0;
    m.edit_boundary(|b| {
        id = b.alloc_soil_spring_id();
        b.soil_springs.push(SoilSpringDef {
            id,
            name: "Pile".into(),
            members,
            m: 1.0e7,
            b0_x: 1.2,
            b0_y: 0.8,
            ground_z: 0.0,
            ..Default::default()
        });
    })
    .unwrap();
    id
}

/// Vertical pile, nodes every `step` from z=0 down to z=-depth,
/// members top→bottom.  Returns (model, nodes, members).
fn pile(step: f64, depth: f64) -> (EditModel, Vec<NodeId>, Vec<MemberId>) {
    let mut m = EditModel::new();
    let n = (depth / step).round() as usize;
    let nodes: Vec<NodeId> = (0..=n)
        .map(|i| m.add_node(0.0, 0.0, -(i as f64) * step).unwrap())
        .collect();
    let members: Vec<MemberId> = nodes
        .windows(2)
        .map(|w| m.add_member(w[0], w[1]).unwrap())
        .collect();
    // Realistic pile section (D = 1.2 m solid circle) so the
    // deflection shape is a pile shape, not a wire on springs.
    let sid = m
        .add_section(
            "Pile D1.2",
            crate::properties::SectionShape::User(crate::properties::UserShape::SolidCircle {
                d: 1.2,
            }),
        )
        .unwrap();
    m.assign_properties(&members, None, Some(sid)).unwrap();
    (m, nodes, members)
}

#[test]
fn kh_distribution_hand_calc() {
    // Nodes z = 2, 0, -2, -4, -6 (2 m segments), ground_z = 0,
    // m = 1e7 N/m4, b0x = 1.2, b0y = 0.8.
    // Below ground: z=-2 (depth 2, kh 2e7, trib 2) Kx = 4.8e7;
    // z=-4 (depth 4, kh 4e7, trib 2) Kx = 9.6e7;
    // z=-6 toe (depth 6, kh 6e7, trib 1) Kx = 7.2e7.  Ky = Kx*2/3.
    let mut m = EditModel::new();
    let nodes: Vec<NodeId> = [2.0, 0.0, -2.0, -4.0, -6.0]
        .iter()
        .map(|&z| m.add_node(0.0, 0.0, z).unwrap())
        .collect();
    let members: Vec<u32> = nodes
        .windows(2)
        .map(|w| m.add_member(w[0], w[1]).unwrap().0)
        .collect();
    add_def(&mut m, members);
    let exp = m.soil_spring_expansion().unwrap();
    assert_eq!(exp.len(), 3, "above/at ground: no spring");
    let want = [
        (nodes[2], 2.0, 2.0e7, 2.0, 4.8e7),
        (nodes[3], 4.0, 4.0e7, 2.0, 9.6e7),
        (nodes[4], 6.0, 6.0e7, 1.0, 7.2e7),
    ];
    for (g, (node, depth, kh, trib, kx)) in exp.iter().zip(want) {
        assert_eq!(g.node, node.0);
        assert!((g.depth - depth).abs() < 1e-12);
        assert!((g.kh / kh - 1.0).abs() < 1e-12, "kh {}", g.kh);
        assert!((g.trib - trib).abs() < 1e-12);
        assert!((g.k.0 / kx - 1.0).abs() < 1e-12, "Kx {}", g.k.0);
        assert!(
            (g.k.1 / (kx * 0.8 / 1.2) - 1.0).abs() < 1e-12,
            "Ky {}",
            g.k.1
        );
        assert_eq!(g.kind, SpringKind::Linear, "bidirectional default");
        assert!(!g.inclined);
    }
    // b0 factor scales both widths (GUI-editable partial coeff).
    m.edit_boundary(|b| b.soil_springs[0].b0_factor = 0.9)
        .unwrap();
    let exp = m.soil_spring_expansion().unwrap();
    assert!((exp[0].k.0 / (4.8e7 * 0.9) - 1.0).abs() < 1e-12);
    assert!((exp[0].b0.0 - 1.08).abs() < 1e-12);
    // Preview of the same definition agrees (dialog path).
    let def = m.soil_springs()[0].clone();
    let prev = m.soil_spring_preview(&def).unwrap();
    assert_eq!(prev.len(), exp.len());
    assert_eq!(prev[1].k, exp[1].k);
    // Ground default = chain top; presets are partial-labelled.
    assert_eq!(m.soil_ground_default(&def.members), Some(2.0));
    assert!(M_PRESETS.iter().all(|p| p.quality == "partial"));
    // No section-library section: no silent equivalent-rectangle b0.
    assert_eq!(m.member_section_b0(def.members[0]), None);
    assert_eq!(SoilSpringDef::default().m, crate::boundary::DEFAULT_M);
}

#[test]
fn cantilever_pile_deflection_sanity_and_convergence() {
    // 10 m pile, head at ground (z=0), Fx = 100 kN at the head,
    // m = 1e7, b0 = 1.2/0.8.  Out-of-plane / vertical DOFs held,
    // Ux/Ry free: bending in the XZ plane on m-method springs.
    let solve = |step: f64| {
        let (mut m, nodes, members) = pile(step, 10.0);
        add_def(&mut m, members.iter().map(|x| x.0).collect());
        let hold = SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, Some(0.0)]);
        for &n in &nodes {
            m.set_support(n, hold).unwrap();
        }
        m.set_nodal_load(
            nodes[0],
            NodalLoadSpec {
                fx: 100e3,
                ..Default::default()
            },
        )
        .unwrap();
        let an = compute_analysis(&m, SolverBackend::default()).unwrap();
        (m, nodes, an)
    };
    let (_m, nodes, an) = solve(1.0);
    // Section width fill source: D1.2 circle bounding box.
    let (w, d) = _m
        .member_section_b0(_m.soil_springs()[0].members[0])
        .unwrap();
    assert!((w - 1.2).abs() < 1e-9 && (d - 1.2).abs() < 1e-9);
    let rep = &an.soil_springs;
    assert!(rep.has_defs && !rep.one_sided && !rep.inclined);
    assert_eq!(rep.total_springs, 10, "z=-1..-10");
    let rows = &rep.cases[0].rows;
    // Equilibrium: spring forces balance the head load.
    let sum_fx: f64 = rows.iter().map(|r| r.fx).sum();
    println!(
        "B1b cantilever pile: z=-1 ux {:.4} mm, sum Fx {:.1} N, max p {:.1} kPa",
        rows[0].ux * 1e3,
        sum_fx,
        rows.iter().map(|r| r.pressure()).fold(0.0, f64::max) / 1e3
    );
    assert!((sum_fx / -100e3 - 1.0).abs() < 1e-6, "ΣFx {sum_fx}");
    // Head deflects most, displacement decays with depth and the
    // toe barely moves; pressure p = -kh*ux peaks below ground.
    let head_ux = an.cases[0].result.displacements[0];
    assert!(head_ux > 0.0, "head moves with the load");
    assert!(rows[0].ux > 0.0 && rows[0].ux < head_ux);
    assert!(
        rows.iter().all(|r| r.ux.abs() < head_ux),
        "below-ground |ux| under head ux: {:?}",
        rows.iter().map(|r| r.ux).collect::<Vec<_>>()
    );
    assert!(
        rows.last().unwrap().ux.abs() < head_ux,
        "toe quieter than head"
    );
    for r in rows {
        assert!((r.px + r.kh * r.ux).abs() < 1e-6 * r.kh * r.ux.abs().max(1.0));
        assert!((r.fx + r.kx * r.ux).abs() < 1e-6 * r.fx.abs().max(1.0));
    }
    let _ = nodes;
    // Mesh convergence: 0.5 m segments change the head deflection
    // only slightly (discrete-spring model is consistent).
    let (_m2, _n2, an2) = solve(0.5);
    let head2 = an2.cases[0].result.displacements[0];
    println!(
        "B1b pile head ux: 1.0 m mesh {:.4} mm, 0.5 m mesh {:.4} mm",
        head_ux * 1e3,
        head2 * 1e3
    );
    assert!(
        (head2 / head_ux - 1.0).abs() < 0.05,
        "mesh convergence {head_ux} vs {head2}"
    );
    // Stiffer soil (m x4) deflects less; softer (m/4) more.
    let (mut m3, nodes3, members3) = pile(1.0, 10.0);
    add_def(&mut m3, members3.iter().map(|x| x.0).collect());
    m3.edit_boundary(|b| b.soil_springs[0].m *= 4.0).unwrap();
    let hold = SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, Some(0.0)]);
    for &n in &nodes3 {
        m3.set_support(n, hold).unwrap();
    }
    m3.set_nodal_load(
        nodes3[0],
        NodalLoadSpec {
            fx: 100e3,
            ..Default::default()
        },
    )
    .unwrap();
    let an3 = compute_analysis(&m3, SolverBackend::default()).unwrap();
    assert!(an3.cases[0].result.displacements[0] < head_ux);
}

#[test]
fn multi_chain_validation_and_branch_reject() {
    // Two piles (x=0 and x=3) in one definition: two chains.
    let mut m = EditModel::new();
    let mut members = Vec::new();
    for x in [0.0, 3.0] {
        let nodes: Vec<NodeId> = [0.0, -2.0, -4.0]
            .iter()
            .map(|&z| m.add_node(x, 0.0, z).unwrap())
            .collect();
        for w in nodes.windows(2) {
            members.push(m.add_member(w[0], w[1]).unwrap().0);
        }
    }
    add_def(&mut m, members.clone());
    let exp = m.soil_spring_expansion().unwrap();
    assert_eq!(exp.len(), 4, "2 chains x 2 below-ground nodes");
    assert_eq!(
        exp.iter().map(|g| g.chain).collect::<Vec<_>>(),
        vec![0, 0, 1, 1]
    );
    // Overlap: same member in a second definition is hard-rejected
    // and rolled back.
    let bad = m.edit_boundary(|b| {
        let id = b.alloc_soil_spring_id();
        b.soil_springs.push(SoilSpringDef {
            id,
            members: vec![members[0]],
            ..Default::default()
        });
    });
    assert!(bad.is_err());
    assert_eq!(m.soil_springs().len(), 1, "rolled back");
    // Missing member / m <= 0 / b0 <= 0 rejected.
    for f in [
        (|b: &mut BoundaryData| b.soil_springs[0].members.push(999)) as fn(&mut BoundaryData),
        |b: &mut BoundaryData| b.soil_springs[0].m = 0.0,
        |b: &mut BoundaryData| b.soil_springs[0].b0_x = -1.0,
        |b: &mut BoundaryData| b.soil_springs[0].b0_factor = 0.0,
        |b: &mut BoundaryData| b.soil_springs[0].ground_z = f64::NAN,
    ] {
        assert!(m.edit_boundary(f).is_err());
    }
    // Branching chain: expansion error names the definition.
    let (mut m2, nodes, mem) = pile(2.0, 4.0);
    let side = m2.add_node(2.0, 0.0, -2.0).unwrap();
    let branch = m2.add_member(nodes[1], side).unwrap();
    let mut ids: Vec<u32> = mem.iter().map(|x| x.0).collect();
    ids.push(branch.0);
    add_def(&mut m2, ids);
    let e = m2.soil_spring_expansion().unwrap_err();
    assert!(format!("{e:?}").contains("branches"), "{e:?}");
    // Closed loop rejected too.
    let mut m3 = EditModel::new();
    let a = m3.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m3.add_node(0.0, 0.0, -2.0).unwrap();
    let c = m3.add_node(2.0, 0.0, -2.0).unwrap();
    let ids = vec![
        m3.add_member(a, b).unwrap().0,
        m3.add_member(b, c).unwrap().0,
        m3.add_member(c, a).unwrap().0,
    ];
    add_def(&mut m3, ids);
    assert!(m3.soil_spring_expansion().is_err());
    // Inclined pile is flagged (global X/Y, partial).
    let mut m4 = EditModel::new();
    let a = m4.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m4.add_node(2.0, 0.0, -4.0).unwrap();
    let id = m4.add_member(a, b).unwrap().0;
    add_def(&mut m4, vec![id]);
    let exp = m4.soil_spring_expansion().unwrap();
    assert!(exp[0].inclined);
}

#[test]
fn node_local_axes_keep_global_springs() {
    // Kx != Ky with node axes rotated 90 deg about Z: the head
    // deflection under Fx must match the no-axes model (springs
    // stay global, not local).
    let solve = |axes: bool| {
        let (mut m, nodes, members) = pile(1.0, 6.0);
        add_def(&mut m, members.iter().map(|x| x.0).collect());
        if axes {
            // Below-ground nodes only: the head load stays global
            // (nodal loads act in node axes too).
            m.edit_boundary(|b| {
                for n in &nodes[1..] {
                    b.node_axes.push(NodeAxes {
                        node: n.0,
                        angles_deg: [0.0, 0.0, 90.0],
                    });
                }
            })
            .unwrap();
        }
        // Only Uz/Rz held: invariant under the Rz node-axes
        // rotation, so supports cannot mask the spring directions.
        let hold = SupportSpec::custom([None, None, Some(0.0), None, None, Some(0.0)]);
        for &n in &nodes {
            m.set_support(n, hold).unwrap();
        }
        m.set_nodal_load(
            nodes[0],
            NodalLoadSpec {
                fx: 50e3,
                ..Default::default()
            },
        )
        .unwrap();
        compute_analysis(&m, SolverBackend::default())
            .unwrap()
            .cases[0]
            .result
            .displacements[0]
    };
    let (a, b) = (solve(false), solve(true));
    assert!((b / a - 1.0).abs() < 1e-9, "global springs {a} vs {b}");
}

#[test]
fn reference_upkeep_delete_divide_merge_copy_renumber() {
    // Delete member / node cascade.
    let (mut m, _n, members) = pile(2.0, 6.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    m.delete_member(members[0]).unwrap();
    assert_eq!(m.soil_springs()[0].members.len(), 2);
    let (mut m, nodes, members) = pile(2.0, 6.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    m.delete_node_cascade(nodes[1]).unwrap();
    assert_eq!(m.soil_springs()[0].members, vec![members[2].0]);
    m.delete_node_cascade(nodes[2]).unwrap();
    assert!(m.soil_springs().is_empty(), "empty definition dropped");
    // Divide: pieces inherit (regeneration), expansion follows.
    let (mut m, _n, members) = pile(6.0, 6.0);
    add_def(&mut m, vec![members[0].0]);
    let pieces = m.divide_members(&[members[0]], 3).unwrap();
    assert_eq!(m.soil_springs()[0].members.len(), 3);
    assert!(
        pieces
            .iter()
            .all(|p| m.soil_springs()[0].members.contains(&p.0))
    );
    assert_eq!(m.soil_spring_expansion().unwrap().len(), 3);
    // Merge back: membership survives on the merged element.
    let removed = m.merge_members(&pieces).unwrap();
    assert_eq!(removed.len(), 2);
    assert_eq!(m.soil_springs()[0].members, vec![members[0].0]);
    assert_eq!(m.soil_spring_expansion().unwrap().len(), 1);
    // Copy follows opts.boundary (pile group array), ground_z
    // follows a vertical translation.
    let (mut m, _n, members) = pile(2.0, 4.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    let sel = EditSelection {
        members: members.clone(),
        ..Default::default()
    };
    m.transform_selection(
        &sel,
        &TransformSpec::Translate {
            delta: [3.0, 0.0, -1.0],
        },
        TransformMode::Copy { times: 1 },
        CopyOptions::default(),
    )
    .unwrap();
    assert_eq!(m.soil_springs().len(), 2, "cloned definition");
    assert_eq!(m.soil_springs()[1].members.len(), 2);
    assert!(m.soil_springs()[1].name.contains("copy"));
    assert_eq!(m.soil_springs()[1].ground_z, -1.0);
    assert_eq!(m.soil_spring_expansion().unwrap().len(), 4);
    let (mut m, _n, members) = pile(2.0, 4.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    let sel = EditSelection {
        members,
        ..Default::default()
    };
    m.transform_selection(
        &sel,
        &TransformSpec::Translate {
            delta: [3.0, 0.0, 0.0],
        },
        TransformMode::Copy { times: 1 },
        CopyOptions {
            boundary: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(m.soil_springs().len(), 1, "boundary off: no clone");
    // Renumbering members follows the definition.
    let (mut m, _n, members) = pile(2.0, 4.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    let map = m.renumber_members(NumberingOrder::Zxy, 101);
    let want: Vec<u32> = members.iter().map(|x| map[x].0).collect();
    assert_eq!(m.soil_springs()[0].members, want);
    assert!(m.soil_spring_expansion().is_ok());
}

#[test]
fn combo_rows_superpose_and_envelope_clears() {
    let (mut m, nodes, members) = pile(1.0, 6.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    let hold = SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, Some(0.0)]);
    for &n in &nodes {
        m.set_support(n, hold).unwrap();
    }
    m.set_nodal_load(
        nodes[0],
        NodalLoadSpec {
            fx: 80e3,
            ..Default::default()
        },
    )
    .unwrap();
    let case = m.load_cases()[0].id;
    let add = m.add_load_combination("ULS").unwrap();
    m.set_combination_terms(add, vec![ComboTerm { case, factor: 1.5 }])
        .unwrap();
    let env = m.add_load_combination("ENV").unwrap();
    m.set_combination_terms(env, vec![ComboTerm { case, factor: 1.0 }])
        .unwrap();
    m.edit_loads(|l| {
        l.combos.push(crate::loads::ComboExt {
            combo: env.0,
            kind: crate::loads::ComboKind::EnvelopeMax,
            sub: Vec::new(),
            dyn_terms: Vec::new(),
        });
    })
    .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let rep = &an.soil_springs;
    let case_fx = rep.cases[0].rows[0].fx;
    let combo = rep
        .rows_of(crate::app_state::ActiveResult::Combination, add.0)
        .expect("add combo rows");
    assert!((combo[0].fx / (1.5 * case_fx) - 1.0).abs() < 1e-12);
    assert!(
        rep.rows_of(crate::app_state::ActiveResult::Combination, env.0)
            .is_none(),
        "envelope cleared"
    );
    // Field helper: resultant pressure, NaN off-pile.
    let field = soil_spring_field(&rep.cases[0].rows, m.nodes().len());
    assert!(field[0].is_nan(), "head at ground: no spring");
    assert!(field[1].is_finite() && field[1] > 0.0);
    // One-sided kind: stored, analysed linear, warned.
    m.edit_boundary(|b| b.soil_springs[0].kind = SpringKind::CompressionOnly)
        .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    assert!(an.soil_springs.one_sided);
    assert!(
        an.soil_springs
            .messages()
            .iter()
            .any(|(w, t)| *w && t.contains("linear"))
    );
}

#[test]
fn persistence_roundtrip_and_old_files() {
    let (mut m, _n, members) = pile(2.0, 4.0);
    add_def(&mut m, members.iter().map(|x| x.0).collect());
    let json = crate::persistence::serialize_project(&m).unwrap();
    assert!(json.contains("soil_springs"), "{json}");
    let back = crate::persistence::deserialize_project(&json).unwrap();
    assert_eq!(back.soil_springs(), m.soil_springs());
    assert_eq!(
        back.boundary().next_soil_spring_id,
        m.boundary().next_soil_spring_id
    );
    // Old files: no soil fields.
    let b: BoundaryData = serde_json::from_str("{}").unwrap();
    assert!(b.soil_springs.is_empty());
    let d = SoilSpringDef::default();
    assert_eq!(d.kind, SpringKind::Linear, "bidirectional default");
    assert_eq!(d.b0_factor, 1.0);
    // Dangling member reference in a file is a hard error.
    let bad = json.replace("\"members\":[1,2]", "\"members\":[1,999]");
    if bad != json {
        assert!(crate::persistence::deserialize_project(&bad).is_err());
    }
}
