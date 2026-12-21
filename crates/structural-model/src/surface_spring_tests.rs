//! B1a surface-spring tests: expansion, compression-only iteration
//! benchmarks (eccentric raft uplift vs discrete rigid-body hand
//! calc, retaining wall), reference upkeep and persistence.

use super::*;
use crate::app_state::{SolverBackend, compute_analysis};
use crate::boundary::{
    BoundaryData, GeneralSpring, NodeAxes, SpringKind, SurfaceSpringControl, SurfaceSpringDef,
    SurfaceSpringDirection,
};
use crate::edit_model::{
    ComboTerm, CopyOptions, EditSelection, NodalLoadSpec, NodeId, SupportSpec, TransformMode,
    TransformSpec,
};

fn in_plane() -> SupportSpec {
    // Ux, Uy, Rz restrained; Uz / Rx / Ry free (raft on springs).
    SupportSpec::custom([Some(0.0), Some(0.0), None, None, None, Some(0.0)])
}

fn add_def(m: &mut EditModel, plates: Vec<u32>, ks: f64) {
    m.edit_boundary(|b| {
        let id = b.alloc_surface_spring_id();
        b.surface_springs.push(SurfaceSpringDef {
            id,
            name: "Raft".into(),
            plates,
            ks,
            ..Default::default()
        });
    })
    .unwrap();
}

/// Rigid strip raft 2 m (x) × 1 m (y), two 1×1 plates, ks = 1e7,
/// eccentric load P = 1 MN with resultant at x = 1.8 m.
/// Discrete rigid-body hand calc (lumped areas 0.5 / 1.0 / 0.5 m² at
/// x = 0 / 1 / 2): linear p = (−0.30, +0.50, +1.30) MPa;
/// compression-only (x = 0 lifted) p = (0, +0.20, +1.60) MPa,
/// settlement at x = 2 is 0.16 m.
fn eccentric_raft() -> (EditModel, Vec<NodeId>, Vec<u32>) {
    let mut m = EditModel::new();
    let mut n = Vec::new();
    for x in [0.0, 1.0, 2.0] {
        for y in [0.0, 1.0] {
            n.push(m.add_node(x, y, 0.0).unwrap());
        }
    }
    // n: [x0y0, x0y1, x1y0, x1y1, x2y0, x2y1]
    let p1 = m.add_plate(&[n[0], n[2], n[3], n[1]]).unwrap();
    let p2 = m.add_plate(&[n[2], n[4], n[5], n[3]]).unwrap();
    m.edit_plates(|d| {
        for p in &mut d.plates {
            p.thickness = 5.0; // near-rigid raft for the hand calc
        }
    })
    .unwrap();
    for &id in &n {
        m.set_support(id, in_plane()).unwrap();
    }
    add_def(&mut m, vec![p1, p2], 1.0e7);
    let p = 1.0e6;
    for (id, f) in [
        (n[2], -0.1 * p),
        (n[3], -0.1 * p),
        (n[4], -0.4 * p),
        (n[5], -0.4 * p),
    ] {
        m.set_nodal_load(
            id,
            NodalLoadSpec {
                fz: f,
                ..Default::default()
            },
        )
        .unwrap();
    }
    (m, n, vec![p1, p2])
}

fn pressure_at(rows: &[SoilPressureRow], node: NodeId) -> f64 {
    rows.iter()
        .find(|r| r.node == node.0)
        .map(|r| r.pressure)
        .unwrap_or(f64::NAN)
}

#[test]
fn eccentric_raft_uplift_redistributes_pressure() {
    let (m, n, _) = eccentric_raft();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let rep = &an.surface_springs;
    assert!(rep.iterated && !rep.switch_off);
    let c = &rep.cases[0];
    println!(
        "B1a eccentric raft: iterations {} converged {} lifted {:?}",
        c.iterations, c.converged, c.lifted_nodes
    );
    for r in &c.pressures {
        println!(
            "  N{} area {:.2} p {:.1} kPa {}",
            r.node,
            r.area,
            r.pressure / 1e3,
            r.status()
        );
    }
    assert!(c.converged && !c.oscillated);
    assert_eq!(c.lifted_nodes, vec![n[0].0, n[1].0], "x=0 edge lifts");
    // Hand calc (2 % for plate flexibility / shear).
    assert!(pressure_at(&c.pressures, n[0]).abs() < 1.0, "lifted p = 0");
    let p1 = pressure_at(&c.pressures, n[2]);
    let p2 = pressure_at(&c.pressures, n[4]);
    assert!((p1 / 0.20e6 - 1.0).abs() < 0.02, "p(x=1) {p1}");
    assert!((p2 / 1.60e6 - 1.0).abs() < 0.02, "p(x=2) {p2}");
    // Symmetry across y and equilibrium: Σ p·A = P.
    assert!((pressure_at(&c.pressures, n[3]) - p1).abs() < 1e-6 * p1);
    let total: f64 = c.pressures.iter().map(|r| r.force).sum();
    assert!((total / 1.0e6 - 1.0).abs() < 0.01, "ΣF {total}");
    // Settlement at the loaded edge ≈ 0.16 m.
    let uz = an.cases[0].result.displacements[4 * 6 + 2];
    assert!((-uz / 0.16 - 1.0).abs() < 0.02, "uz {uz}");
    // Message log names the lifted nodes, no warning when converged.
    let msgs = rep.messages();
    assert!(
        msgs.iter().any(|(w, t)| !w && t.contains("2 lifted node")),
        "{msgs:?}"
    );
}

#[test]
fn switch_off_and_linear_kind_show_tension_indicator() {
    // Switch off: linear solve, p(x=0) = −0.30 MPa, explicit warning.
    let (mut m, n, _) = eccentric_raft();
    m.edit_boundary(|b| b.surface_spring_control.enabled = false)
        .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let rep = &an.surface_springs;
    assert!(rep.switch_off && !rep.iterated);
    let p0 = pressure_at(&rep.cases[0].pressures, n[0]);
    assert!((p0 / -0.30e6 - 1.0).abs() < 0.02, "linear p0 {p0}");
    assert!(
        rep.messages()
            .iter()
            .any(|(w, t)| *w && t.contains("switch is OFF")),
        "{:?}",
        rep.messages()
    );
    // Linear kind: no iteration, tension warning from negative p.
    let (mut m, n, _) = eccentric_raft();
    m.edit_boundary(|b| b.surface_springs[0].kind = SpringKind::Linear)
        .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    assert!(!an.surface_springs.iterated);
    assert!(pressure_at(&an.surface_springs.cases[0].pressures, n[0]) < 0.0);
    assert!(
        an.surface_springs
            .messages()
            .iter()
            .any(|(w, t)| *w && t.contains("negative")),
        "{:?}",
        an.surface_springs.messages()
    );
}

#[test]
fn uniform_settlement_pressure_is_ks_times_w() {
    let mut m = EditModel::new();
    let n: Vec<NodeId> = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]
        .iter()
        .map(|p| m.add_node(p[0], p[1], 0.0).unwrap())
        .collect();
    let pid = m.add_plate(&n).unwrap();
    for &id in &n {
        m.set_support(id, in_plane()).unwrap();
        m.set_nodal_load(
            id,
            NodalLoadSpec {
                fz: -1.0e5,
                ..Default::default()
            },
        )
        .unwrap();
    }
    add_def(&mut m, vec![pid], 2.0e7);
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let c = &an.surface_springs.cases[0];
    assert!(c.converged && c.lifted_nodes.is_empty());
    for r in &c.pressures {
        // p = P/A = 4e5/4 = 1e5 Pa exactly (symmetry).
        assert!((r.pressure / 1.0e5 - 1.0).abs() < 1e-9, "{r:?}");
        assert_eq!(r.status(), "contact");
    }
    let uz = an.cases[0].result.displacements[2];
    assert!((-uz / 0.005 - 1.0).abs() < 1e-9, "w = p/ks = 5 mm, uz {uz}");
    // Expansion invariant: spring_index points at the solver spring.
    let exp = m.surface_spring_expansion().unwrap();
    let fm = m.to_frame_model().unwrap();
    assert_eq!(fm.springs().len(), exp.len());
    for g in &exp {
        let s = &fm.springs()[g.spring_index];
        assert_eq!(s.node, g.node_index);
        assert!((s.k[2][2] - g.k).abs() < 1e-9 * g.k);
        assert_eq!(
            s.only,
            structural_analysis::SpringDirection::CompressionOnly
        );
    }
}

#[test]
fn retaining_wall_plate_normal_sign_and_lift_off() {
    // Wall in the YZ plane (x = 0), soil at x < 0 pushing +x:
    // plate winding gives local +z = +X, so n = +X (flip = false).
    let mut m = EditModel::new();
    let mut n = Vec::new();
    for z in [0.0, 1.0, 2.0, 3.0] {
        for y in [0.0, 1.0] {
            n.push(m.add_node(0.0, y, z).unwrap());
        }
    }
    let mut plates = Vec::new();
    for i in 0..3 {
        plates.push(
            m.add_plate(&[n[2 * i], n[2 * i + 1], n[2 * i + 3], n[2 * i + 2]])
                .unwrap(),
        );
    }
    m.edit_plates(|d| {
        for p in &mut d.plates {
            p.thickness = 0.3;
        }
    })
    .unwrap();
    for (i, &id) in n.iter().enumerate() {
        // Uy + Rz everywhere; base also pinned in Ux/Uz.
        let mut dofs = [None, Some(0.0), None, None, None, Some(0.0)];
        if i < 2 {
            dofs[0] = Some(0.0);
            dofs[2] = Some(0.0);
        }
        m.set_support(id, SupportSpec::custom(dofs)).unwrap();
    }
    m.edit_boundary(|b| {
        let id = b.alloc_surface_spring_id();
        b.surface_springs.push(SurfaceSpringDef {
            id,
            name: "Wall".into(),
            plates: plates.clone(),
            ks: 1.0e7,
            direction: SurfaceSpringDirection::PlateNormal,
            flip: false,
            kind: SpringKind::CompressionOnly,
        });
    })
    .unwrap();
    let exp = m.surface_spring_expansion().unwrap();
    assert!(exp.iter().all(|g| (g.n[0] - 1.0).abs() < 1e-12), "n = +X");
    // Case 1 (active): load into the soil (−x).
    for id in [n[6], n[7]] {
        m.set_nodal_load(
            id,
            NodalLoadSpec {
                fx: -5.0e4,
                ..Default::default()
            },
        )
        .unwrap();
    }
    // Case 2: load away from the soil (+x) — lift-off.
    let c2 = m.add_load_case("away").unwrap();
    m.set_active_case(c2).unwrap();
    for id in [n[6], n[7]] {
        m.set_nodal_load(
            id,
            NodalLoadSpec {
                fx: 5.0e4,
                ..Default::default()
            },
        )
        .unwrap();
    }
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let (into, away) = (&an.surface_springs.cases[0], &an.surface_springs.cases[1]);
    println!(
        "B1a retaining wall: into-soil max p {:.1} kPa, away lifted {:?}",
        into.pressures
            .iter()
            .map(|r| r.pressure)
            .fold(0.0, f64::max)
            / 1e3,
        away.lifted_nodes
    );
    assert!(into.converged && into.lifted_nodes.is_empty());
    assert!(
        into.pressures.iter().all(|r| r.pressure >= 0.0)
            && into.pressures.iter().any(|r| r.pressure > 1.0e4),
        "compression into soil: {:?}",
        into.pressures
    );
    assert!(away.converged);
    assert_eq!(away.lifted_nodes.len(), 6, "all above-base nodes lift");
    assert!(
        away.pressures
            .iter()
            .filter(|r| r.node_index >= 2)
            .all(|r| r.pressure == 0.0 && r.fully_lifted),
        "{:?}",
        away.pressures
    );
}

#[test]
fn inclined_plate_general_spring_matrix_and_kind() {
    let mut m = EditModel::new();
    let n: Vec<NodeId> = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 0.0],
    ]
    .iter()
    .map(|p| m.add_node(p[0], p[1], p[2]).unwrap())
    .collect();
    let pid = m.add_plate(&n).unwrap();
    m.edit_boundary(|b| {
        let id = b.alloc_surface_spring_id();
        b.surface_springs.push(SurfaceSpringDef {
            id,
            name: "Inclined".into(),
            plates: vec![pid],
            ks: 1.0e7,
            direction: SurfaceSpringDirection::PlateNormal,
            flip: true,
            kind: SpringKind::CompressionOnly,
        });
    })
    .unwrap();
    let exp = m.surface_spring_expansion().unwrap();
    // Winding normal (-1,0,1)/√2, flipped to (1,0,-1)/√2.
    let s = std::f64::consts::FRAC_1_SQRT_2;
    for g in &exp {
        assert!(
            (g.n[0] - s).abs() < 1e-12 && (g.n[2] + s).abs() < 1e-12,
            "{g:?}"
        );
        // Area √2, lumped √2/4 each.
        assert!((g.area - s / 2.0).abs() < 1e-12, "area {}", g.area);
    }
    let fm = m.to_frame_model().unwrap();
    for g in &exp {
        let sp = &fm.springs()[g.spring_index];
        assert_eq!(
            sp.only,
            structural_analysis::SpringDirection::CompressionOnly,
            "kind survives the general-spring path"
        );
        for a in 0..3 {
            for c in 0..3 {
                let want = g.k * g.n[a] * g.n[c];
                assert!((sp.k[a][c] - want).abs() < 1e-9 * g.k, "k[{a}][{c}]");
            }
        }
    }
}

#[test]
fn node_local_axes_transform_the_spring() {
    let (mut m, n, _) = eccentric_raft();
    // Tilt every raft node's local axes about X by 30°: the spring
    // must stay a global-Z spring, i.e. matrix k·(R n)(R n)ᵀ in the
    // node DOF axes, not diag SDz.
    m.edit_boundary(|b| {
        for id in &n {
            b.node_axes.push(NodeAxes {
                node: id.0,
                angles_deg: [30.0, 0.0, 0.0],
            });
        }
    })
    .unwrap();
    let exp = m.surface_spring_expansion().unwrap();
    let fm = m.to_frame_model().unwrap();
    for g in &exp {
        let r = fm.node_axes(g.node_index).expect("axes set");
        let mv = [r[0][2], r[1][2], r[2][2]]; // R · (0,0,1)
        let sp = &fm.springs()[g.spring_index];
        for a in 0..3 {
            for c in 0..3 {
                let want = g.k * mv[a] * mv[c];
                assert!(
                    (sp.k[a][c] - want).abs() < 1e-9 * g.k,
                    "node {} k[{a}][{c}] {} vs {want}",
                    g.node,
                    sp.k[a][c]
                );
            }
        }
        assert!(sp.k[1][2].abs() > 0.1 * g.k, "off-diagonal present");
    }
}

#[test]
fn validation_overlap_missing_and_ks() {
    let (mut m, _n, plates) = eccentric_raft();
    // Overlap across definitions: hard reject + rollback.
    let bad = m.edit_boundary(|b| {
        let id = b.alloc_surface_spring_id();
        b.surface_springs.push(SurfaceSpringDef {
            id,
            plates: vec![plates[0]],
            ..Default::default()
        });
    });
    assert!(bad.is_err());
    assert_eq!(m.surface_springs().len(), 1, "rolled back");
    // Missing plate / ks ≤ 0 / duplicate inside one definition.
    for def in [
        SurfaceSpringDef {
            id: 9,
            plates: vec![999],
            ..Default::default()
        },
        SurfaceSpringDef {
            id: 9,
            plates: vec![plates[0]],
            ks: 0.0,
            ..Default::default()
        },
    ] {
        let mut b = m.boundary().clone();
        b.surface_springs.clear();
        b.next_surface_spring_id = 10;
        b.surface_springs.push(def);
        assert!(m.set_boundary(b).is_err());
    }
    // Control validation.
    let mut ctl = SurfaceSpringControl::default();
    ctl.slack_factor = 1.0;
    assert!(ctl.validate().is_err());
    ctl = SurfaceSpringControl::default();
    ctl.disp_band = -1.0;
    assert!(ctl.validate().is_err());
}

#[test]
fn reference_upkeep_delete_refine_copy_mirror() {
    // Delete plate (UI/AI entry point: edit_plates remove_plates).
    let (mut m, _n, plates) = eccentric_raft();
    m.edit_plates(|d| d.remove_plates(&[plates[0]])).unwrap();
    assert_eq!(m.surface_springs()[0].plates, vec![plates[1]]);
    m.edit_plates(|d| d.remove_plates(&[plates[1]])).unwrap();
    assert!(m.surface_springs().is_empty(), "empty definition dropped");
    // Delete node cascade.
    let (mut m, n, plates) = eccentric_raft();
    m.delete_node_cascade(n[0]).unwrap();
    assert_eq!(m.surface_springs()[0].plates, vec![plates[1]]);
    let _ = n;
    // Refine: children inherit the definition.
    let (mut m, _n, plates) = eccentric_raft();
    let rep = m.refine_plates(&[plates[0]]).unwrap();
    let def = &m.surface_springs()[0];
    assert!(def.plates.len() > 2, "children inherited: {:?}", def.plates);
    assert!(def.plates.contains(&plates[1]));
    assert!(rep.new_plates.iter().all(|p| def.plates.contains(p)));
    let area: f64 = m
        .surface_spring_expansion()
        .unwrap()
        .iter()
        .map(|g| g.area)
        .sum();
    assert!((area - 2.0).abs() < 1e-9, "total area preserved {area}");
    // Copy follows opts.boundary.
    let (mut m, _n, plates) = eccentric_raft();
    let sel = EditSelection {
        plates: plates.clone(),
        ..Default::default()
    };
    m.transform_selection(
        &sel,
        &TransformSpec::Translate {
            delta: [0.0, 5.0, 0.0],
        },
        TransformMode::Copy { times: 1 },
        CopyOptions::default(),
    )
    .unwrap();
    assert_eq!(m.surface_springs().len(), 2, "cloned definition");
    assert_eq!(m.surface_springs()[1].plates.len(), 2);
    assert!(m.surface_springs()[1].name.contains("copy"));
    let (mut m, _n, plates) = eccentric_raft();
    let sel = EditSelection {
        plates,
        ..Default::default()
    };
    m.transform_selection(
        &sel,
        &TransformSpec::Translate {
            delta: [0.0, 5.0, 0.0],
        },
        TransformMode::Copy { times: 1 },
        CopyOptions {
            boundary: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(m.surface_springs().len(), 1, "boundary off: no clone");
    // Mirror copy in a horizontal plane toggles GlobalZ flip.
    let (mut m, _n, plates) = eccentric_raft();
    let sel = EditSelection {
        plates,
        ..Default::default()
    };
    m.transform_selection(
        &sel,
        &TransformSpec::Mirror {
            point: [0.0, 0.0, 1.0],
            normal: [0.0, 0.0, 1.0],
        },
        TransformMode::Copy { times: 1 },
        CopyOptions::default(),
    )
    .unwrap();
    assert_eq!(m.surface_springs().len(), 2);
    assert!(m.surface_springs()[1].flip, "soil side mirrored");
    assert!(!m.surface_springs()[0].flip);
}

#[test]
fn persistence_roundtrip_and_old_files() {
    let (m, _n, _p) = eccentric_raft();
    let json = crate::persistence::serialize_project(&m).unwrap();
    assert!(json.contains("surface_springs"), "{json}");
    let back = crate::persistence::deserialize_project(&json).unwrap();
    assert_eq!(back.surface_springs(), m.surface_springs());
    assert_eq!(
        back.boundary().next_surface_spring_id,
        m.boundary().next_surface_spring_id
    );
    // Old files: no surface fields, general spring without kind.
    let b: BoundaryData = serde_json::from_str("{}").unwrap();
    assert!(b.surface_springs.is_empty() && b.surface_spring_control.enabled);
    let g: GeneralSpring = serde_json::from_str(
        r#"{"node":1,"k":[[1,0,0,0,0,0],[0,1,0,0,0,0],[0,0,1,0,0,0],[0,0,0,1,0,0],[0,0,0,0,1,0],[0,0,0,0,0,1]]}"#,
    )
    .unwrap();
    assert_eq!(g.kind, SpringKind::Linear);
    let d = SurfaceSpringDef::default();
    assert_eq!(d.kind, SpringKind::CompressionOnly, "default comp-only");
    assert_eq!(d.ks, crate::boundary::DEFAULT_KS);
    // Dangling plate reference in a file is a hard error.
    let bad = json.replace("\"plates\":[1,2]", "\"plates\":[1,999]");
    if bad != json {
        assert!(crate::persistence::deserialize_project(&bad).is_err());
    }
}

#[test]
fn combo_pressure_superposes_and_envelope_clears() {
    let (mut m, n, _p) = eccentric_raft();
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
    let rep = &an.surface_springs;
    let case_p2 = pressure_at(&rep.cases[0].pressures, n[4]);
    let combo = rep
        .pressures_of(crate::app_state::ActiveResult::Combination, add.0)
        .expect("add combo rows");
    assert!((pressure_at(combo, n[4]) / (1.5 * case_p2) - 1.0).abs() < 1e-12);
    assert!(
        rep.pressures_of(crate::app_state::ActiveResult::Combination, env.0)
            .is_none(),
        "envelope cleared"
    );
}

#[test]
fn iteration_cap_flags_not_converged_and_mechanism_errors() {
    let (mut m, _n, _p) = eccentric_raft();
    m.edit_boundary(|b| b.surface_spring_control.max_iterations = 1)
        .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let c = &an.surface_springs.cases[0];
    assert!(!c.converged && c.iterations == 1);
    assert!(
        an.surface_springs
            .messages()
            .iter()
            .any(|(w, t)| *w && t.contains("NOT converged")),
        "{:?}",
        an.surface_springs.messages()
    );
    // Upward load: every spring lifts, raft is a mechanism.
    let (mut m, n, _p) = eccentric_raft();
    for id in n {
        m.set_nodal_load(
            id,
            NodalLoadSpec {
                fz: 2.5e5,
                ..Default::default()
            },
        )
        .unwrap();
    }
    // The slack factor keeps the system solvable, so full lift-off
    // is flagged as no-contact instead of a singular-matrix error.
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    let c = &an.surface_springs.cases[0];
    assert_eq!(c.lifted.len(), an.surface_springs.total_springs);
    assert!(
        an.surface_springs
            .messages()
            .iter()
            .any(|(w, t)| *w && t.contains("ALL springs lifted")),
        "{:?}",
        an.surface_springs.messages()
    );
}

#[test]
fn cable_and_face_iteration_merge() {
    // Collinear cables (one goes slack) + eccentric raft, same case.
    let (mut m, _n, _p) = eccentric_raft();
    let a = m.add_node(0.0, 10.0, 0.0).unwrap();
    let b = m.add_node(20.0, 10.0, 0.0).unwrap();
    let c = m.add_node(10.0, 10.0, 0.0).unwrap();
    let mut cables = Vec::new();
    for (i, j) in [(a, c), (c, b)] {
        let e = m.add_member(i, j).unwrap();
        m.set_member_section(e, 1.95e11, 7.5e10, 5.0e-3, 1e-9, 1e-9, 1e-9)
            .unwrap();
        cables.push(e);
    }
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    m.set_nodal_load(
        c,
        NodalLoadSpec {
            fx: 1.0e5,
            ..Default::default()
        },
    )
    .unwrap();
    m.edit_loads(|l| {
        for e in &cables {
            l.cable.elements.push(crate::cable::CableDef {
                member: e.0,
                kind: 0,
                value: 1.0e5,
                ernst: false,
            });
        }
        l.cable.linear.tension_only = true;
    })
    .unwrap();
    let an = compute_analysis(&m, SolverBackend::default()).unwrap();
    assert_eq!(an.cable_linear.tension_only.len(), 1);
    assert!(an.cable_linear.tension_only[0].converged);
    assert_eq!(an.cable_linear.tension_only[0].slack.len(), 1);
    let c0 = &an.surface_springs.cases[0];
    assert!(c0.converged && c0.lifted_nodes.len() == 2, "{c0:?}");
}

#[test]
fn hysteresis_band_and_field_helpers() {
    use SpringKind::*;
    // Active comp-only lifts only above +band.
    assert!(spring_active(CompressionOnly, 0.5e-9, true, 1e-9));
    assert!(!spring_active(CompressionOnly, 2e-9, true, 1e-9));
    // Lifted re-engages only below −band.
    assert!(!spring_active(CompressionOnly, -0.5e-9, false, 1e-9));
    assert!(spring_active(CompressionOnly, -2e-9, false, 1e-9));
    assert!(spring_active(Linear, 1.0, false, 0.0));
    assert!(!spring_active(TensionOnly, -1.0, true, 0.0));
    // Field: NaN where no spring, area-weighted across definitions.
    let rows = vec![
        SoilPressureRow {
            def_id: 1,
            def_name: "a".into(),
            node: 1,
            node_index: 0,
            area: 1.0,
            pressure: 100.0,
            force: 100.0,
            lifted: false,
            fully_lifted: false,
        },
        SoilPressureRow {
            def_id: 2,
            def_name: "b".into(),
            node: 1,
            node_index: 0,
            area: 3.0,
            pressure: 200.0,
            force: 600.0,
            lifted: false,
            fully_lifted: false,
        },
    ];
    let f = soil_pressure_field(&rows, 3);
    assert_eq!(f[0], 175.0);
    assert!(f[1].is_nan() && f[2].is_nan());
    // Range: lo = min(0, lo).
    assert_eq!(
        soil_pressure_range(&[50.0, 100.0, f64::NAN]),
        Some((0.0, 100.0))
    );
    assert_eq!(soil_pressure_range(&[-5.0, 100.0]), Some((-5.0, 100.0)));
    assert_eq!(soil_pressure_range(&[f64::NAN]), None);
    // Presets are labelled partial.
    assert!(
        KS_PRESETS
            .iter()
            .all(|p| p.quality == "partial" && p.ks > 0.0)
    );
}

#[test]
fn lumped_areas_tri_and_distorted_quad() {
    use structural_analysis::{ShellElement3D, ShellFormulation};
    let tri =
        ShellElement3D::tri([0, 1, 2], 0.2, 2.0e11, 0.25, 7850.0, ShellFormulation::Thin).unwrap();
    let a = tri
        .lumped_areas(&[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 2.0, 0.0]])
        .unwrap();
    assert!(a.iter().all(|x| (x - 1.0).abs() < 1e-12), "A/3 each: {a:?}");
    let quad = ShellElement3D::quad(
        [0, 1, 2, 3],
        0.2,
        2.0e11,
        0.25,
        7850.0,
        ShellFormulation::Thin,
    )
    .unwrap();
    let coords = [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ];
    let a = quad.lumped_areas(&coords).unwrap();
    let total: f64 = a.iter().sum();
    assert!((total - 1.5).abs() < 1e-12, "ΣA = facet area: {a:?}");
    assert!(
        a.iter().max_by(|x, y| x.total_cmp(y)).unwrap()
            > a.iter().min_by(|x, y| x.total_cmp(y)).unwrap(),
        "distorted quad shares are unequal: {a:?}"
    );
    // scale_spring API errors.
    let (m, _n, _p) = eccentric_raft();
    let mut fm = m.to_frame_model().unwrap();
    assert!(fm.scale_spring(999, 0.5).is_err());
    assert!(fm.scale_spring(0, 0.0).is_err());
    let before = fm.springs()[0].k[2][2];
    fm.scale_spring(0, 0.25).unwrap();
    assert!((fm.springs()[0].k[2][2] - 0.25 * before).abs() < 1e-9 * before);
}
