use super::*;
use crate::edit_model::{LoadCaseId, SupportSpec};
use structural_analysis::{Dof3D, FrameSolver3D};

fn solve(m: &EditModel, case: u32) -> structural_analysis::FrameAnalysisResult3D {
    FrameSolver3D::from_model(&m.to_frame_model_for_case(LoadCaseId(case)).unwrap())
        .unwrap()
        .solve()
        .unwrap()
}

#[test]
fn storey_assignment_bands_and_overrides() {
    let mut m = storey_demo();
    let d = m.loads().storey.clone();
    assert_eq!(d.storeys.len(), 3);
    // Base nodes -> F1, floor-1 nodes -> F1 band top? z=3.6 is not <
    // 3.6-1e-9, so band of F2 [3.6,7.2). Top z=10.8 -> F3.
    let at = |z: f64| {
        m.nodes()
            .iter()
            .find(|n| (n.z - z).abs() < 1e-9)
            .map(|n| d.node_storey_of(&m, n.id.0))
            .unwrap()
    };
    assert_eq!(at(0.0), Some(1));
    assert_eq!(at(3.6), Some(2));
    assert_eq!(at(10.8), Some(3));
    // Columns of F1: 9, beams at each floor: 12 per level.
    assert_eq!(d.members_of_storey(&m, 1).len(), 9 + 12);
    // Manual override wins.
    let nid = m.nodes()[0].id.0;
    m.edit_loads(|l| l.storey.node_storey.push((nid, 3)))
        .unwrap();
    assert_eq!(m.loads().storey.node_storey_of(&m, nid), Some(3));
    // Drift levels from defined storeys.
    let lv = d.drift_levels(&m).unwrap();
    assert_eq!(lv.len(), 4);
    assert_eq!(lv[0].0, 0.0);
    assert_eq!(lv[3].0, 10.8);
    assert!(lv.iter().all(|(_, n)| n.len() == 9));
}

#[test]
fn floor_distribution_hand_calc() {
    // 6x4 panel, q = 2000 Pa. Tributary: s=4, peak = q*s/2 = 4000.
    let edges = distribute_floor(6.0, 4.0, 2000.0, FloorDistribution::Tributary, 1.0);
    let total: f64 = edges
        .iter()
        .map(|e| {
            e.total(match e.edge {
                PanelEdge::XMin | PanelEdge::XMax => 4.0,
                _ => 6.0,
            })
        })
        .sum();
    assert!((total - 2000.0 * 24.0).abs() < 1e-9, "{total}");
    for e in &edges {
        assert!((e.peak() - 4000.0).abs() < 1e-9);
    }
    // Short (X-running? ly=4 < lx=6: YMin/YMax length 6 are long ->
    // trapezoid; XMin/XMax length 4 -> triangle total = peak*4/2=8000.
    let tri = edges.iter().find(|e| e.edge == PanelEdge::XMin).unwrap();
    assert!((tri.total(4.0) - 8000.0).abs() < 1e-9);
    // Long trapezoid: plateau 6-4=2 m: total = peak*(2 + 4/2)=16000.
    let trap = edges.iter().find(|e| e.edge == PanelEdge::YMin).unwrap();
    assert!((trap.total(6.0) - 16000.0).abs() < 1e-9);
    // One-way X: two edges uniform q*lx/2 = 6000, total conserved.
    let ow = distribute_floor(6.0, 4.0, 2000.0, FloorDistribution::OneWayX, 1.0);
    assert_eq!(ow.len(), 2);
    assert!((ow[0].peak() - 6000.0).abs() < 1e-9);
    assert!((ow.iter().map(|e| e.total(4.0)).sum::<f64>() - 48000.0).abs() < 1e-9);
    // Square panel: four triangles.
    let sq = distribute_floor(5.0, 5.0, 1000.0, FloorDistribution::Tributary, 1.0);
    assert!(sq.iter().all(|e| (e.total(5.0) - 6250.0).abs() < 1e-9));
    // Yield factor renormalises: total still conserved.
    let yl = distribute_floor(6.0, 4.0, 2000.0, FloorDistribution::TwoWayYield, 1.2);
    let t: f64 = yl
        .iter()
        .map(|e| {
            e.total(match e.edge {
                PanelEdge::XMin | PanelEdge::XMax => 4.0,
                _ => 6.0,
            })
        })
        .sum();
    assert!((t - 48000.0).abs() < 1e-6, "{t}");
}

#[test]
fn demo_floor_loads_reach_solver_and_balance() {
    let m = storey_demo();
    // LL case: office live 2000 Pa x 12 panels x 36 m2 = 864 kN down.
    let ll = m.load_cases().iter().find(|c| c.name == "LL").unwrap().id.0;
    let r = solve(&m, ll);
    let rz: f64 = (0..m.nodes().len())
        .map(|i| r.reaction(i, Dof3D::Uz).unwrap())
        .sum();
    assert!((rz - 864_000.0).abs() < 1.0, "rz={rz}");
    // DL: self weight + floor dead 1500 Pa.
    let r0 = solve(&m, 0);
    let rz0: f64 = (0..m.nodes().len())
        .map(|i| r0.reaction(i, Dof3D::Uz).unwrap())
        .sum();
    let sw: f64 = m
        .members()
        .iter()
        .map(|mm| mm.density * 9.80665 * mm.section.area() * m.member_length(mm.id).unwrap())
        .sum();
    let want = sw + 1500.0 * 12.0 * 36.0;
    assert!((rz0 - want).abs() < 1.0, "rz0={rz0} want={want}");
    // Rigid diaphragm: floor nodes share UX up to rotation about the
    // master; with symmetric wind the corner UX spread is small but
    // the master-slave relation is exact: check two nodes on the same
    // x line at top floor have equal UX (same y? rotation adds -rz*dy;
    // nodes with equal y share UX).
    let wx = m.load_cases().iter().find(|c| c.name == "WX").unwrap().id.0;
    let rw = solve(&m, wx);
    let top: Vec<usize> = m
        .nodes()
        .iter()
        .enumerate()
        .filter(|(_, n)| (n.z - 10.8).abs() < 1e-9 && n.y == 0.0)
        .map(|(i, _)| i)
        .collect();
    let ux0 = rw.displacement(top[0], Dof3D::Ux).unwrap();
    for &i in &top[1..] {
        let ux = rw.displacement(i, Dof3D::Ux).unwrap();
        assert!((ux - ux0).abs() < 1e-12, "{ux} vs {ux0}");
    }
    assert!(ux0 > 0.0);
}

#[test]
fn hydrostatic_resultant_analytic() {
    // Vertical wall plate 4 m wide (Y) x 3 m tall (Z), water surface
    // at z=3: p(z)=rho g (3-z). Resultant = 0.5*rho*g*H^2*W.
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 4.0, 0.0).unwrap();
    let c = m.add_node(0.0, 4.0, 3.0).unwrap();
    let d = m.add_node(0.0, 0.0, 3.0).unwrap();
    for n in [a, b, c, d] {
        m.set_support(n, SupportSpec::fixed()).unwrap();
    }
    let mut pd = m.plates().clone();
    let pid = pd.alloc_id();
    pd.plates.push(crate::plate::EditPlate {
        id: pid,
        nodes: vec![a.0, b.0, c.0, d.0],
        thickness: 0.3,
        material: None,
        kind: Default::default(),
    });
    m.set_plates(pd).unwrap();
    let mut load = PlaneLoad::new(1, 0);
    load.kind = PlaneKind::Hydrostatic;
    load.plates = vec![pid];
    load.dir = [1.0, 0.0, 0.0];
    load.surface_z = 3.0;
    load.rho = 1000.0;
    m.edit_loads(|l| l.storey.plane_loads.push(load.clone()))
        .unwrap();
    let f = plane_load_resultant(&m, &load);
    let want = 0.5 * 1000.0 * 9.80665 * 9.0 * 4.0;
    assert!((f[0] - want).abs() < 1e-6 * want, "{} vs {want}", f[0]);
    // Solver reactions balance it.
    let r = solve(&m, 0);
    let rx: f64 = (0..4).map(|i| r.reaction(i, Dof3D::Ux).unwrap()).sum();
    assert!((rx + want).abs() < 1e-6 * want, "{rx}");
    // Earth pressure: Ka=0.33, gamma=18000, H=3, surcharge 10000:
    // p(z)=Ka*(gamma*(3-z)+10000); resultant over W=4:
    // Ka*W*(gamma*H^2/2 + surcharge*H) = 0.33*4*(81000+30000).
    let mut earth = load.clone();
    earth.kind = PlaneKind::Earth;
    earth.ka = 0.33;
    earth.gamma = 18000.0;
    earth.surcharge = 10000.0;
    let fe = plane_load_resultant(&m, &earth);
    let want_e = 0.33 * 4.0 * (18000.0 * 4.5 + 30000.0);
    assert!(
        (fe[0] - want_e).abs() < 1e-6 * want_e,
        "{} vs {want_e}",
        fe[0]
    );
    // Trapezoidal along Z: p0=0 at z=0, p1=3000 at z=3 -> avg 1500,
    // resultant = 1500 * 12 = 18000.
    let mut trap = load.clone();
    trap.kind = PlaneKind::Trapezoidal;
    trap.p0 = 0.0;
    trap.p1 = 3000.0;
    trap.axis = 2;
    trap.coord0 = 0.0;
    trap.coord1 = 3.0;
    let ft = plane_load_resultant(&m, &trap);
    assert!((ft[0] - 18000.0).abs() < 1e-9, "{}", ft[0]);
}

#[test]
fn group_temperature_fixed_end_forces() {
    // Clamped beam L=4: uniform dT -> axial EA*alpha*dT; gradient
    // dt_grad over h -> end moment EI*alpha*dt_grad/h.
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(4.0, 0.0, 0.0).unwrap();
    let mid = m.add_member(a, b).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    let t = m.add_load_case("T").unwrap();
    m.edit_loads(|l| {
        l.storey.temp_groups.push(TempGroup {
            id: 1,
            name: "TG1".into(),
            case: t.0,
            members: vec![mid.0],
            dt: 20.0,
            dt_grad: 10.0,
            h: 0.5,
        })
    })
    .unwrap();
    let s = m.members()[0].section;
    let alpha = crate::loads::DEFAULT_ALPHA;
    let r = solve(&m, t.0);
    let f = r.member_end_forces(0).unwrap();
    let want_n = s.E() * s.area() * alpha * 20.0;
    assert!(
        (f[0] - want_n).abs() < 1e-9 * want_n,
        "{} vs {want_n}",
        f[0]
    );
    // Gradient about local z depth: curvature ky = alpha*dt/h, moment
    // My = E*Iy*ky (sign per solver convention; magnitude checked).
    let want_m = s.E() * s.iy() * alpha * 10.0 / 0.5;
    let my = f[4].abs().max(f[10].abs());
    assert!((my - want_m).abs() < 1e-9 * want_m, "{my} vs {want_m}");
}

#[test]
fn settlement_group_applies_per_case() {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(4.0, 0.0, 0.0).unwrap();
    m.add_member(a, b).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    let s = m.add_load_case("SM").unwrap();
    m.edit_loads(|l| {
        l.storey.settlement_groups.push(SettlementGroup {
            id: 1,
            name: "SG1".into(),
            case: s.0,
            nodes: vec![b.0],
            disp: [None, None, Some(-0.02), None, None, None],
        })
    })
    .unwrap();
    let r = solve(&m, s.0);
    assert!((r.displacement(1, Dof3D::Uz).unwrap() + 0.02).abs() < 1e-15);
    let r0 = solve(&m, 0);
    assert_eq!(r0.displacement(1, Dof3D::Uz).unwrap(), 0.0);
}

#[test]
fn bom_arithmetic() {
    let m = storey_demo();
    let rows = bill_of_material(&m);
    let conc = rows.iter().find(|r| r.item == "Concrete volume").unwrap();
    // Columns 27 x 0.25x3.6 + beams 36 x 0.18x6.
    let want = 27.0 * 0.25 * 3.6 + 36.0 * 0.18 * 6.0;
    assert!((conc.qty - want).abs() < 1e-9, "{} vs {want}", conc.qty);
    assert!((conc.qty_gross - want * 1.03).abs() < 1e-9);
    let rebar = rows
        .iter()
        .find(|r| r.item == "Longitudinal rebar weight")
        .unwrap();
    // Assumed ratio 1% of concrete volume x 7850.
    assert!((rebar.qty - 0.01 * want * 7850.0).abs() < 1e-6);
    let csv = bom_csv(&rows);
    assert_eq!(csv.lines().count(), rows.len() + 1);
}

#[test]
fn copy_storey_and_pattern_cases() {
    let mut m = storey_demo();
    let (n0, m0) = (m.nodes().len(), m.members().len());
    let (new_id, copied_nodes, copied_members) = copy_storey(&mut m, 3).unwrap();
    assert_eq!(new_id, 4);
    assert_eq!(copied_nodes, 9);
    assert_eq!(copied_members, 9 + 12);
    assert_eq!(m.nodes().len(), n0 + 9);
    assert_eq!(m.members().len(), m0 + 21);
    assert_eq!(m.loads().storey.storeys.len(), 4);
    // Floor panels copied to the new storey.
    assert_eq!(
        m.loads()
            .storey
            .floor_loads
            .iter()
            .filter(|f| f.storey == Some(4))
            .count(),
        4
    );
    // Enlarged model still solves and LL balance grows by one floor.
    let ll = m.load_cases().iter().find(|c| c.name == "LL").unwrap().id.0;
    let r = solve(&m, ll);
    let rz: f64 = (0..m.nodes().len())
        .map(|i| r.reaction(i, Dof3D::Uz).unwrap())
        .sum();
    assert!((rz - 2000.0 * 16.0 * 36.0).abs() < 1.0, "{rz}");
    // Pattern cases.
    let (a, b) = generate_pattern_cases(&mut m).unwrap();
    let d = &m.loads().storey;
    let live_a = d
        .floor_loads
        .iter()
        .filter(|f| f.part == FloorPart::LiveOnly && f.live_case == a)
        .count();
    let live_b = d
        .floor_loads
        .iter()
        .filter(|f| f.part == FloorPart::LiveOnly && f.live_case == b)
        .count();
    assert_eq!(live_a + live_b, 16);
    assert_eq!(live_a, 8);
    // Pattern A carries half the live load.
    let ra = solve(&m, a);
    let rza: f64 = (0..m.nodes().len())
        .map(|i| ra.reaction(i, Dof3D::Uz).unwrap())
        .sum();
    assert!((rza - 2000.0 * 8.0 * 36.0).abs() < 1.0, "{rza}");
}

#[test]
fn grid_snap_and_generation() {
    let grids = generate_grids(3, 6.0, 0.0, 3, 6.0, 0.0, 1);
    assert_eq!(grids.len(), 6);
    assert_eq!(grids[0].label, "1");
    assert_eq!(grids[3].label, "A");
    let (p, hit) = snap_to_grids([5.9, 0.2, 3.6], &grids, 0.5);
    assert_eq!(p, [6.0, 0.0, 3.6]);
    assert_eq!(hit, vec!["2".to_string(), "A".to_string()]);
    let (p2, hit2) = snap_to_grids([3.0, 3.0, 0.0], &grids, 0.5);
    assert_eq!(p2, [3.0, 3.0, 0.0]);
    assert!(hit2.is_empty());
    // Radial grid at 45 degrees.
    let radial = vec![GridLine {
        id: 1,
        label: "R1".into(),
        kind: GridKind::Radial,
        position: 45.0,
    }];
    let (p3, hit3) = snap_to_grids([7.0, 7.2, 0.0], &radial, 0.5);
    assert_eq!(hit3, vec!["R1".to_string()]);
    assert!((p3[0] - p3[1]).abs() < 1e-12);
}

#[test]
fn persistence_round_trip_and_old_defaults() {
    let m = storey_demo();
    let json = crate::persistence::serialize_project(&m).unwrap();
    let m2 = crate::persistence::deserialize_project(&json).unwrap();
    assert_eq!(m2.loads().storey, m.loads().storey);
    // Old file without the storey field loads with defaults.
    let mut v: serde_json::Value = serde_json::from_str(&json).unwrap();
    if let Some(loads) = v
        .get_mut("model")
        .and_then(|m| m.get_mut("loads"))
        .and_then(|l| l.as_object_mut())
    {
        loads.remove("storey");
    }
    let m3 = crate::persistence::deserialize_project(&v.to_string()).unwrap();
    assert!(m3.loads().storey.is_default());
    assert_eq!(m3.loads().storey.yield_factor, 1.0);
    // Bare StoreyData defaults.
    let d: StoreyData = serde_json::from_str("{}").unwrap();
    assert!(d.is_default());
}

#[test]
fn seismic_drift_uses_defined_storeys() {
    // Demo + seismic data: drift rows exist and use storey heights.
    let mut m = storey_demo();
    m.edit_loads(|l| {
        l.seismic.period = 0.6;
    })
    .unwrap();
    let mut p = crate::app_state::Project::empty();
    p.load_model("demo".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let r = crate::seismic_design::run(model, an).unwrap();
    let drift_rows: Vec<_> = r
        .global_rows
        .iter()
        .filter(|x| x.label.starts_with("Inter-storey drift"))
        .collect();
    assert!(!drift_rows.is_empty(), "drift rows from defined storeys");
    assert!(drift_rows.iter().all(|x| x.demand.is_finite()));
    // Storey table with results.
    let combo = &an.combinations[0];
    let rows = storey_table(
        model,
        Some(&combo.result.displacements),
        Some(&combo.result.member_end_forces),
    );
    assert_eq!(rows.len(), 3);
    assert!(rows.iter().all(|x| x.mass > 0.0 && x.stiffness_est > 0.0));
    assert!(rows.iter().all(|x| x.drift.is_some()));
}

// ── MODELING M3: parametric drive + batch copy ───────────────────────

#[test]
fn grid_move_drives_nodes_within_tolerance() {
    let mut m = storey_demo();
    // X grid "2" (id 2) at x = 6: 3 (y) × 4 (levels) = 12 nodes.
    let p = grid_move_preview(&m, 2, 7.5, DEFAULT_DRIVE_TOL).unwrap();
    assert_eq!(p.label, "2");
    assert_eq!(p.nodes.len(), 12);
    assert!((p.delta - 1.5).abs() < 1e-12);
    let applied = apply_grid_move(&mut m, 2, 7.5, DEFAULT_DRIVE_TOL, true).unwrap();
    assert_eq!(applied.nodes, p.nodes);
    assert!(m.nodes().iter().all(|n| (n.x - 6.0).abs() > 0.1));
    assert_eq!(
        m.nodes()
            .iter()
            .filter(|n| (n.x - 7.5).abs() < 1e-9)
            .count(),
        12
    );
    assert_eq!(m.loads().storey.grids[1].position, 7.5);
    // No persistent binding, but the moved nodes sit on the new axis,
    // so the next move captures them again.
    let p2 = grid_move_preview(&m, 2, 6.0, DEFAULT_DRIVE_TOL).unwrap();
    assert_eq!(p2.nodes.len(), 12);
    // Opting out edits the axis only.
    apply_grid_move(&mut m, 2, 6.0, DEFAULT_DRIVE_TOL, false).unwrap();
    assert_eq!(m.loads().storey.grids[1].position, 6.0);
    assert_eq!(
        m.nodes()
            .iter()
            .filter(|n| (n.x - 7.5).abs() < 1e-9)
            .count(),
        12
    );
    // A node 2 mm off the axis is outside the default 1 mm tolerance
    // and inside an edited 5 mm one.
    let nid = m
        .nodes()
        .iter()
        .find(|n| (n.x - 7.5).abs() < 1e-9)
        .unwrap()
        .id;
    let n = m.node(nid).unwrap().clone();
    m.update_node(nid, 6.002, n.y, n.z).unwrap();
    assert_eq!(
        grid_move_preview(&m, 2, 8.0, DEFAULT_DRIVE_TOL)
            .unwrap()
            .nodes
            .len(),
        0
    );
    assert_eq!(
        grid_move_preview(&m, 2, 8.0, 0.005).unwrap().nodes,
        vec![nid.0]
    );
    // Errors: unknown grid, bad tolerance, non-finite position.
    assert!(grid_move_preview(&m, 99, 0.0, DEFAULT_DRIVE_TOL).is_err());
    assert!(grid_move_preview(&m, 2, 0.0, -1.0).is_err());
    assert!(grid_move_preview(&m, 2, f64::NAN, DEFAULT_DRIVE_TOL).is_err());
}

#[test]
fn radial_grid_move_is_not_driven() {
    let mut m = storey_demo();
    m.edit_loads(|l| {
        l.storey.grids.push(GridLine {
            id: 99,
            label: "R1".into(),
            kind: GridKind::Radial,
            position: 45.0,
        });
    })
    .unwrap();
    let before: Vec<(f64, f64)> = m.nodes().iter().map(|n| (n.x, n.y)).collect();
    let p = apply_grid_move(&mut m, 99, 60.0, 1.0, true).unwrap();
    assert!(p.nodes.is_empty(), "radial drive is partial: no nodes move");
    let after: Vec<(f64, f64)> = m.nodes().iter().map(|n| (n.x, n.y)).collect();
    assert_eq!(before, after);
    assert_eq!(m.loads().storey.grids.last().unwrap().position, 60.0);
}

#[test]
fn storey_height_drive_this_and_above() {
    let mut m = storey_demo();
    // F1 height 3.6 -> 4.2 (+0.6): floor-1 and above nodes (27) move,
    // base nodes (9) stay; F2/F3 elevations shift, panels ride.
    let p = storey_change_preview(
        &m,
        1,
        0.0,
        0.6,
        StoreyDriveMode::ThisAndAbove,
        DEFAULT_DRIVE_TOL,
    )
    .unwrap();
    assert_eq!(p.nodes.len(), 27);
    assert_eq!(p.shifted_storeys, vec![1, 2, 3]);
    apply_storey_height(
        &mut m,
        1,
        4.2,
        StoreyDriveMode::ThisAndAbove,
        DEFAULT_DRIVE_TOL,
    )
    .unwrap();
    let d = &m.loads().storey;
    assert!((d.storey(1).unwrap().height - 4.2).abs() < 1e-12);
    assert!((d.storey(2).unwrap().elevation - 4.2).abs() < 1e-12);
    assert!((d.storey(3).unwrap().elevation - 7.8).abs() < 1e-12);
    let zs: Vec<f64> = {
        let mut v: Vec<f64> = m.nodes().iter().map(|n| n.z).collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        v
    };
    assert_eq!(zs.len(), 4);
    assert!((zs[1] - 4.2).abs() < 1e-9 && (zs[3] - 11.4).abs() < 1e-9);
    // Assignment caliber preserved: same member counts per storey.
    assert_eq!(d.members_of_storey(&m, 1).len(), 21);
    assert_eq!(d.members_of_storey(&m, 3).len(), 21);
    // Floor panels of every storey rode up by 0.6.
    assert!(
        d.floor_loads
            .iter()
            .all(|f| ((f.z - 0.6) / 3.6).fract().abs() < 1e-9)
    );
    // Still solves.
    let ll = m.load_cases().iter().find(|c| c.name == "LL").unwrap().id.0;
    let _ = solve(&m, ll);
}

#[test]
fn storey_height_drive_floor_only_and_elevation() {
    let mut m = storey_demo();
    // FloorOnly: only the 9 floor-1 nodes move; definitions above stay.
    let p = apply_storey_height(
        &mut m,
        1,
        4.2,
        StoreyDriveMode::FloorOnly,
        DEFAULT_DRIVE_TOL,
    )
    .unwrap();
    assert_eq!(p.nodes.len(), 9);
    assert_eq!(p.shifted_storeys, vec![1]);
    let d = &m.loads().storey;
    assert!((d.storey(2).unwrap().elevation - 3.6).abs() < 1e-12);
    assert_eq!(
        m.nodes()
            .iter()
            .filter(|n| (n.z - 4.2).abs() < 1e-9)
            .count(),
        9
    );
    // Panels of F1 rode, F2 panels did not.
    assert!(
        d.floor_loads
            .iter()
            .filter(|f| f.storey == Some(1))
            .all(|f| (f.z - 4.2).abs() < 1e-9)
    );
    assert!(
        d.floor_loads
            .iter()
            .filter(|f| f.storey == Some(2))
            .all(|f| (f.z - 7.2).abs() < 1e-9)
    );
    // Elevation drive, this-and-above: F2 base 3.6 -> 4.0 moves the
    // F2 band and everything above (nodes at z >= 3.6: but the floor-1
    // nodes now sit at 4.2 after the step above, so 27 nodes move).
    let mut m2 = storey_demo();
    let p2 = apply_storey_elevation(
        &mut m2,
        2,
        4.0,
        StoreyDriveMode::ThisAndAbove,
        DEFAULT_DRIVE_TOL,
    )
    .unwrap();
    assert_eq!(p2.nodes.len(), 27);
    let d2 = &m2.loads().storey;
    assert!((d2.storey(2).unwrap().elevation - 4.0).abs() < 1e-12);
    assert!((d2.storey(2).unwrap().height - 3.6).abs() < 1e-12);
    assert!((d2.storey(3).unwrap().elevation - 7.6).abs() < 1e-12);
    assert_eq!(
        m2.nodes()
            .iter()
            .filter(|n| (n.z - 3.6).abs() < 1e-9)
            .count(),
        0
    );
    // Invalid: height would go non-positive, unknown storey.
    assert!(apply_storey_height(&mut m2, 1, 0.0, StoreyDriveMode::ThisAndAbove, 0.001).is_err());
    assert!(apply_storey_height(&mut m2, 99, 4.0, StoreyDriveMode::ThisAndAbove, 0.001).is_err());
}

#[test]
fn batch_copy_storeys_with_height_list() {
    let mut m = storey_demo();
    let (n0, m0) = (m.nodes().len(), m.members().len());
    let rep = copy_storeys(&mut m, 3, &[3.6, 3.6, 4.2]).unwrap();
    assert_eq!(rep.storeys.len(), 3);
    assert_eq!(rep.total_nodes, 27);
    assert_eq!(rep.total_members, 63);
    assert_eq!(m.nodes().len(), n0 + 27);
    assert_eq!(m.members().len(), m0 + 63);
    let d = &m.loads().storey;
    assert_eq!(d.storeys.len(), 6);
    let names: Vec<&str> = rep.storeys.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, ["F3 (copy 1)", "F3 (copy 2)", "F3 (copy 3)"]);
    // Elevations chain: 10.8, 14.4, 18.0; top floor at 22.2.
    let elevs: Vec<f64> = rep.storeys.iter().map(|s| s.elevation).collect();
    assert!((elevs[0] - 10.8).abs() < 1e-9);
    assert!((elevs[1] - 14.4).abs() < 1e-9);
    assert!((elevs[2] - 18.0).abs() < 1e-9);
    assert!((rep.storeys[2].height - 4.2).abs() < 1e-12);
    let top = m.nodes().iter().map(|n| n.z).fold(f64::MIN, f64::max);
    assert!((top - 22.2).abs() < 1e-9, "top {top}");
    // Floor panels copied per new storey (4 bays each).
    for s in &rep.storeys {
        assert_eq!(
            d.floor_loads
                .iter()
                .filter(|f| f.storey == Some(s.id))
                .count(),
            4
        );
    }
    // The 4.2 m storey's columns really are 4.2 m: assignment counts.
    assert_eq!(d.members_of_storey(&m, rep.storeys[2].id).len(), 21);
    // Solves; LL grows to 6 floors.
    let ll = m.load_cases().iter().find(|c| c.name == "LL").unwrap().id.0;
    let r = solve(&m, ll);
    let rz: f64 = (0..m.nodes().len())
        .map(|i| r.reaction(i, Dof3D::Uz).unwrap())
        .sum();
    assert!((rz - 2000.0 * 24.0 * 36.0).abs() < 1.0, "{rz}");
    // Validation.
    assert!(copy_storeys(&mut m, 3, &[]).is_err());
    assert!(copy_storeys(&mut m, 3, &[0.0]).is_err());
    assert!(copy_storeys(&mut m, 3, &vec![3.6; MAX_BATCH_STOREYS + 1]).is_err());
    assert!(copy_storeys(&mut m, 99, &[3.6]).is_err());
}

#[test]
fn param_prefs_defaults_and_sanitize() {
    let p = ParamPrefs::default();
    assert_eq!(p.drive_tol, 0.001);
    assert!(p.move_nodes_with_grid);
    assert_eq!(p.storey_mode, StoreyDriveMode::ThisAndAbove);
    assert!(p.is_default());
    // Older settings JSON without the fields loads as defaults.
    let q: ParamPrefs = serde_json::from_str("{}").unwrap();
    assert_eq!(q, p);
    let bad: ParamPrefs = serde_json::from_str(r#"{"drive_tol": -5}"#).unwrap();
    assert_eq!(bad.sanitized().drive_tol, DEFAULT_DRIVE_TOL);
    assert_eq!(
        StoreyDriveMode::parse("floor_only"),
        Some(StoreyDriveMode::FloorOnly)
    );
    assert_eq!(StoreyDriveMode::parse("nope"), None);
}
