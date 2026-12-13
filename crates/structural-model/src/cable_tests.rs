//! P10 app-level tests: cable elements in the frame model, pretension
//! loads, nonlinear cases, ULF, wizards, persistence.

use super::*;
use crate::app_state::Project;

fn two_point_cable(kind: u8, value: f64) -> (EditModel, MemberId) {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(100.0, 0.0, 0.0).unwrap();
    let e = m.add_member(a, b).unwrap();
    m.set_member_section(e, 1.95e11, 7.5e10, 5.0e-3, 1e-9, 1e-9, 1e-9)
        .unwrap();
    m.set_member_density(e, 8000.0).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    m.edit_loads(|l| {
        l.cable.elements.push(CableDef {
            member: e.0,
            kind,
            value,
            ernst: true,
        })
    })
    .unwrap();
    (m, e)
}

#[test]
fn cable_element_uses_ernst_modulus_and_released_moments() {
    let (m, e) = two_point_cable(0, 1.0e6);
    let fm = m.to_frame_model_for_case(LoadCaseId(0)).unwrap();
    let s = fm.member(0).unwrap().section();
    let w = 8000.0 * G * 5.0e-3;
    let expect = ernst_modulus(1.95e11, w / 5.0e-3, 100.0, 1.0e6 / 5.0e-3);
    assert!((s.E() - expect).abs() < 1e-3, "{} vs {expect}", s.E());
    assert!(fm.member(0).unwrap().releases().end_ry && fm.member(0).unwrap().releases().start_rz);
    assert!(
        m.cable_linear_modulus(m.member(e).unwrap(), m.cable().element(e.0).unwrap()) < 1.95e11
    );
}

#[test]
fn pretension_load_gives_its_force_between_fixed_ends() {
    let (mut m, e) = two_point_cable(0, 1.0e6);
    let pt = m.add_load_case("PT").unwrap();
    m.edit_loads(|l| {
        l.cable.pretensions.push(PretensionLoad {
            case: pt.0,
            member: e.0,
            force: 5.0e5,
        })
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("pt".into(), m);
    p.solve().unwrap();
    let r = &p.analysis.as_ref().unwrap().cases[1].result;
    let n = 0.5 * (r.member_end_forces[0][6] - r.member_end_forces[0][0]);
    assert!((n - 5.0e5).abs() < 1e-6 * 5.0e5, "N = {n}");
}

#[test]
fn nonlinear_catenary_case_reaches_the_target_horizontal_force() {
    // Horizontal-force pretension H = 400 kN: the nonlinear DL case (self
    // weight on) reproduces H at the supports.
    let (mut m, _) = two_point_cable(1, 4.0e5);
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    m.edit_loads(|l| l.cable.control.cases = vec![0]).unwrap();
    let r = m.run_cable_nonlinear().unwrap().unwrap();
    let c = &r.nonlinear[0];
    assert!(c.converged);
    assert!(
        (c.cables[0].3 - 4.0e5).abs() < 1e-6 * 4.0e5,
        "H {}",
        c.cables[0].3
    );
    assert!(
        (c.result.reactions[0] + 4.0e5).abs() < 1e-3 * 4.0e5,
        "Rx {}",
        c.result.reactions[0]
    );
    // Full-model result layout.
    assert_eq!(c.result.member_end_forces.len(), 1);
}

#[test]
fn cable_stayed_wizard_ulf_flattens_the_deck() {
    let input = CableStayedInput::default();
    let m = cable_stayed_wizard(&input).unwrap();
    assert_eq!(m.cable().elements.len(), 4 * input.cables);
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let def = model.cable().ulf[0].clone();
    let out = model.run_ulf(&def, &an.cases).unwrap();
    eprintln!("ULF factors {:?}", out.factors);
    // Lower bounds hold to round-off (LDP/NNLS vertex: ~1e-8 of 1e6 N ≈ 0.01 N).
    for (c, (n, v, _)) in def.constraints.iter().zip(&out.responses) {
        match c.bound {
            0 => assert!(v.abs() <= 1e-9, "{n}: {v}"),
            2 => assert!(*v >= c.v1 * (1.0 - 1e-7), "{n}: {v}"),
            _ => assert!(v.abs() <= input.ulf_side_tolerance + 1e-9, "{n}: {v}"),
        }
    }
    for (c, f) in &out.factors {
        assert!(*f >= -1e-9, "case {c}: factor {f}");
    }
    // The ULF combination reproduces the zero deflections.
    let mut m2 = model.clone();
    let combo = m2.ulf_combination(&def, &out).unwrap();
    let mut p2 = Project::empty();
    p2.load_model("cs2".into(), m2);
    p2.solve().unwrap();
    let an2 = p2.analysis.as_ref().unwrap();
    let cr = an2
        .combinations
        .iter()
        .find(|c| c.combination == combo)
        .unwrap();
    let model2 = p2.model.as_ref().unwrap();
    for c in &def.constraints {
        let v = model2.ulf_response(&cr.result, c).unwrap();
        match c.bound {
            0 => assert!(v.abs() <= 1e-8, "{}: {v}", c.name),
            2 => assert!(v >= c.v1 * (1.0 - 1e-8), "{}: {v}", c.name),
            _ => assert!(
                v.abs() <= input.ulf_side_tolerance + 1e-8,
                "{}: {v}",
                c.name
            ),
        }
    }
    // Cable forces: tension in every cable under the ULF combination.
    for d in &model2.cable().elements {
        let mi = model2.member_index(MemberId(d.member)).unwrap();
        let f = cr.result.member_end_forces[mi];
        assert!(
            0.5 * (f[6] - f[0]) > 0.0,
            "cable {} in compression",
            d.member
        );
    }
    eprintln!("ULF factors {:?}", out.factors);
}

#[test]
fn cable_stayed_wizard_harp_and_stages_run() {
    let input = CableStayedInput {
        layout: 1,
        cables: 3,
        stages: true,
        ..Default::default()
    };
    let m = cable_stayed_wizard(&input).unwrap();
    assert_eq!(m.construction().stages.len(), 3 + 2);
    let st = m.run_stages().unwrap().unwrap();
    assert_eq!(st.stage_names.len(), 5);
    assert!(st.active.last().unwrap().iter().all(|a| *a));
}

#[test]
fn suspension_wizard_dead_load_state_matches_form_finding() {
    let input = SuspensionInput::default();
    let (h, _, _, _) = suspension_form(&input).unwrap();
    let m = suspension_wizard(&input).unwrap();
    let r = m.run_cable_nonlinear().unwrap().unwrap();
    let c = &r.nonlinear[0];
    assert!(c.converged, "{:?} {:?}", c.iterations, c.history);
    // Main-cable horizontal force ≈ form-finding H.
    let main: Vec<f64> = c
        .cables
        .iter()
        .filter(|x| x.3 > 0.5 * h)
        .map(|x| x.3)
        .collect();
    let hmax = main.iter().copied().fold(0.0, f64::max);
    assert!((hmax - h).abs() / h < 0.03, "H {hmax} vs form {h}");
    // Deck stays close to its geometry (initial equilibrium state).
    let deck_dy = m
        .nodes()
        .iter()
        .enumerate()
        .filter(|(_, n)| n.z.abs() < 1e-9 && n.x > 0.0 && n.x < input.main_span)
        .map(|(i, _)| c.result.displacements[i * 6 + 2].abs())
        .fold(0.0, f64::max);
    eprintln!("suspension: H form {h:.4e}, H NL {hmax:.4e}, max deck |dy| {deck_dy:.4} m");
    assert!(deck_dy < input.main_span / 500.0, "deck moves {deck_dy} m");
}

#[test]
fn cable_data_round_trips_and_old_files_have_none() {
    let m = cable_stayed_wizard(&CableStayedInput {
        cables: 2,
        ..Default::default()
    })
    .unwrap();
    let json = crate::persistence::serialize_project(&m).unwrap();
    let back = crate::persistence::deserialize_project(&json).unwrap();
    assert_eq!(back.cable(), m.cable());
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.cable.is_default());
    // Deleting a cable element removes its definition and pretensions.
    let mut m2 = back.clone();
    let id = MemberId(m2.cable().elements[0].member);
    m2.delete_member(id).unwrap();
    assert!(m2.cable().element(id.0).is_none());
    assert!(m2.cable().pretensions.iter().all(|p| p.member != id.0));
}

#[test]
fn wizard_models_solve_linearly_for_every_case() {
    use structural_analysis::FrameSolver3D;
    let models = [
        cable_stayed_wizard(&CableStayedInput::default()).unwrap(),
        suspension_wizard(&SuspensionInput::default()).unwrap(),
    ];
    for (k, m) in models.iter().enumerate() {
        for case in m.load_cases() {
            let fm = m
                .to_frame_model_for_case(case.id)
                .map_err(|e| e.message())
                .unwrap();
            let s = FrameSolver3D::from_model_with_axial(&fm, None).unwrap();
            s.solve()
                .unwrap_or_else(|e| panic!("model {k} case {}: {e}", case.name));
        }
    }
}

/// P10 follow-up: the staged solver clears the base model's fixed DOFs, so
/// the auto-constraint of nodes carried only by cables must be re-derived
/// per step.  A planar V of two cables (free apex, self weight + apex load)
/// was singular in a construction-stage analysis before.
#[test]
fn staged_pure_cable_node_keeps_its_auto_constraint() {
    use crate::stage::{LoadGroup, StageDef};
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(20.0, 0.0, 0.0).unwrap();
    let c = m.add_node(10.0, -5.0, 0.0).unwrap();
    let mut cables = Vec::new();
    for (i, j) in [(a, c), (b, c)] {
        let e = m.add_member(i, j).unwrap();
        m.set_member_section(e, 1.95e11, 7.5e10, 5.0e-3, 1e-9, 1e-9, 1e-9)
            .unwrap();
        m.set_member_density(e, 8000.0).unwrap();
        cables.push(e);
    }
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    let dl = m.load_cases()[0].id;
    m.set_case_self_weight(dl, true).unwrap();
    m.set_active_case(dl).unwrap();
    m.set_nodal_load(
        c,
        crate::edit_model::NodalLoadSpec {
            fy: -1.0e5,
            ..Default::default()
        },
    )
    .unwrap();
    m.edit_loads(|l| {
        for e in &cables {
            l.cable.elements.push(CableDef {
                member: e.0,
                kind: 0,
                value: 1.0e6,
                ernst: true,
            });
        }
        l.stage.load_groups.push(LoadGroup {
            name: "DL".into(),
            cases: vec![dl.0],
        });
        l.stage.stages.push(StageDef {
            name: "CS1".into(),
            duration: 10.0,
            loads_on: vec!["DL".into()],
            ..Default::default()
        });
    })
    .unwrap();
    // The linear case solves (auto-constraint in the frame model).
    let lin = m.to_frame_model_for_case(dl).unwrap().solve().unwrap();
    let (sm, _) = m.staged_model().unwrap().unwrap();
    assert!(
        sm.cable_members.iter().all(|&x| x),
        "both members are cables"
    );
    // Without the flags the staged step is singular (the P10 bug).
    let mut old = sm.clone();
    old.cable_members.clear();
    assert!(
        old.analyze().is_err(),
        "pure-cable apex must be singular without the auto-constraint"
    );
    // With them it solves and matches the linear case at the end of CS1.
    let r = sm.analyze().unwrap();
    let end = r.to_result(r.stage_total(0).unwrap());
    let ci = 2;
    for d in 0..3 {
        let (u, v) = (end.displacements[6 * ci + d], lin.displacements[6 * ci + d]);
        assert!(
            (u - v).abs() <= 1e-9 + 1e-6 * v.abs(),
            "dof {d}: staged {u} vs linear {v}"
        );
    }
    assert!(end.displacements[6 * ci + 1] < 0.0, "apex moves down");
    // And through the app path.
    assert!(m.run_stages().unwrap().is_some());
}

/// Two collinear cables a–c–b, horizontal load at c: the linear (Ernst
/// truss) analysis puts the far cable into compression (−F/2) and reports
/// it; the tension-only iteration (P10 follow-up) makes it slack, the near
/// cable then carries F and the displacement doubles.
fn collinear_cables(tension_only: bool) -> Project {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(20.0, 0.0, 0.0).unwrap();
    let c = m.add_node(10.0, 0.0, 0.0).unwrap();
    let mut cables = Vec::new();
    for (i, j) in [(a, c), (c, b)] {
        let e = m.add_member(i, j).unwrap();
        m.set_member_section(e, 1.95e11, 7.5e10, 5.0e-3, 1e-9, 1e-9, 1e-9)
            .unwrap();
        cables.push(e);
    }
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    let dl = m.load_cases()[0].id;
    m.set_active_case(dl).unwrap();
    m.set_nodal_load(
        c,
        crate::edit_model::NodalLoadSpec {
            fx: 1.0e5,
            ..Default::default()
        },
    )
    .unwrap();
    m.edit_loads(|l| {
        for e in &cables {
            l.cable.elements.push(CableDef {
                member: e.0,
                kind: 0,
                value: 1.0e5,
                ernst: false,
            });
        }
        l.cable.linear.tension_only = tension_only;
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("collinear".into(), m);
    p.solve().unwrap();
    p
}

#[test]
fn linear_cable_compression_is_reported() {
    let p = collinear_cables(false);
    let an = p.analysis.as_ref().unwrap();
    let r = &an.cases[0].result;
    let n: Vec<f64> = p
        .model
        .as_ref()
        .unwrap()
        .cable_axial(r)
        .iter()
        .map(|x| x.2)
        .collect();
    assert!(
        (n[0] - 5.0e4).abs() < 1e-6 * 5.0e4 && (n[1] + 5.0e4).abs() < 1e-6 * 5.0e4,
        "N {n:?}"
    );
    assert_eq!(an.cable_linear.compressed.len(), 1);
    assert_eq!(an.cable_linear.compressed[0].1.len(), 1);
    assert!(
        an.cable_linear.tension_only.is_empty(),
        "default off (Civil NX equivalent truss)"
    );
    let msgs = an.cable_linear.messages();
    assert!(
        msgs.iter()
            .any(|(w, t)| *w && t.contains("1 cable(s) in compression") && t.contains("E1")),
        "{msgs:?}"
    );
}

#[test]
fn tension_only_iteration_makes_compressed_cables_slack() {
    let p = collinear_cables(true);
    let an = p.analysis.as_ref().unwrap();
    let r = &an.cases[0].result;
    let n: Vec<f64> = p
        .model
        .as_ref()
        .unwrap()
        .cable_axial(r)
        .iter()
        .map(|x| x.2)
        .collect();
    assert!(
        (n[0] - 1.0e5).abs() < 1e-5 * 1.0e5,
        "near cable carries F: {n:?}"
    );
    assert!(n[1].abs() < 1.0, "slack cable ~0: {n:?}");
    let ux = r.displacements[6 * 2];
    let expect = 1.0e5 * 10.0 / (1.95e11 * 5.0e-3);
    assert!((ux - expect).abs() < 1e-5 * expect, "ux {ux} vs {expect}");
    let t = &an.cable_linear.tension_only[0];
    assert!(
        t.converged && t.iterations == 2 && t.slack == vec![1],
        "{t:?}"
    );
    assert!(an.cable_linear.compressed.is_empty() || an.cable_linear.compressed[0].1[0].1 > -1.0);
}

#[test]
fn linear_cable_control_validates_and_old_files_default() {
    let mut c = LinearCableControl::default();
    assert!(!c.tension_only && c.validate().is_ok());
    c.slack_factor = 0.0;
    assert!(c.validate().is_err());
    let d: CableData = serde_json::from_str("{}").unwrap();
    assert_eq!(d.linear, LinearCableControl::default());
    assert!(
        !serde_json::to_string(&CableData::default())
            .unwrap()
            .contains("linear")
    );
}

#[test]
fn stayed_wizard_unit_pt_cases_are_info_and_ulf_combo_is_all_tension() {
    // P10 configuration: tower–deck on a bearing (P10c default is fixed,
    // where DL alone compresses the short stays — see the fixed variant).
    let m = cable_stayed_wizard(&CableStayedInput {
        deck_pylon_fixed: false,
        ..Default::default()
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let dl = an.cases.iter().find(|c| c.name == "DL").unwrap();
    assert!(model.compressed_cables(&dl.result).is_empty());
    let def = model.cable().ulf[0].clone();
    let out = model.run_ulf(&def, &an.cases).unwrap();
    let mut m2 = model.clone();
    let combo = m2.ulf_combination(&def, &out).unwrap();
    let mut p2 = Project::empty();
    p2.load_model("cs2".into(), m2);
    p2.solve().unwrap();
    let an2 = p2.analysis.as_ref().unwrap();
    let cname = an2
        .combinations
        .iter()
        .find(|c| c.combination == combo)
        .unwrap()
        .name
        .clone();
    assert!(
        !an2.cable_linear
            .compressed
            .iter()
            .any(|(n, _)| n == &format!("Combo {cname}")),
        "ULF combination must have all cables in tension"
    );
    // Unit PT cases relieve the other cables by design: info, not warnings.
    assert!(
        an2.cable_linear.compressed.is_empty(),
        "{:?}",
        an2.cable_linear.compressed
    );
    assert_eq!(
        an2.cable_linear.compressed_pretension.len(),
        2 * CableStayedInput::default().cables
    );
    assert!(an2.cable_linear.messages().iter().all(|(warn, _)| !warn));
}

/// The P10 screenshot's "−30.6 kN" of the shortest stay under DL is the
/// i-end value of the inclined equivalent truss: the axial component of its
/// self weight makes T i ≠ T j; the mean axial force is a small tension.
#[test]
fn stayed_wizard_shortest_stay_under_dl_is_mean_tension() {
    // P10 screenshot configuration: tower–deck on a bearing.
    let m = cable_stayed_wizard(&CableStayedInput {
        deck_pylon_fixed: false,
        ..Default::default()
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let dl = an.cases.iter().find(|c| c.name == "DL").unwrap();
    let mut seen = false;
    for (id, mi, n) in model.cable_axial(&dl.result) {
        let f = dl.result.member_end_forces[mi];
        assert!(n >= 0.0, "cable {id}: mean N {n}");
        if -f[0] < 0.0 {
            seen = true;
            // T j − T i = axial self-weight component w·L·sinθ.
            let mem = model.member(MemberId(id)).unwrap();
            let (a, b) = (
                model.node(mem.node_i).unwrap(),
                model.node(mem.node_j).unwrap(),
            );
            let (dx, dy, dz) = (b.x - a.x, b.y - a.y, b.z - a.z);
            let l = (dx * dx + dy * dy + dz * dz).sqrt();
            eprintln!(
                "cable {id}: T i {:.1} T j {:.1} mean {n:.1} N, L {l:.2} m, dy/L {:.3}",
                -f[0],
                f[6],
                dy / l
            );
        }
    }
    assert!(
        seen,
        "shortest stays show an i-end compression from self weight"
    );
    assert!(
        an.cable_linear.compressed.iter().all(|(n, _)| n != "DL"),
        "DL mean forces are tensions"
    );
}

/// P10c default (tower–deck fixed): DL alone (no stay pretension) puts the
/// short stays near the pylon into compression — the fixed deck carries the
/// load by bending — but the ULF completed state has every stay in tension.
#[test]
fn stayed_wizard_fixed_ulf_combo_is_all_tension() {
    let m = cable_stayed_wizard(&CableStayedInput::default()).unwrap();
    assert!(CableStayedInput::default().deck_pylon_fixed);
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let def = model.cable().ulf[0].clone();
    let out = model.run_ulf(&def, &an.cases).unwrap();
    let mut m2 = model.clone();
    let combo = m2.ulf_combination(&def, &out).unwrap();
    let mut p2 = Project::empty();
    p2.load_model("cs2".into(), m2);
    p2.solve().unwrap();
    let an2 = p2.analysis.as_ref().unwrap();
    let cname = an2
        .combinations
        .iter()
        .find(|c| c.combination == combo)
        .unwrap()
        .name
        .clone();
    assert!(
        !an2.cable_linear
            .compressed
            .iter()
            .any(|(n, _)| n == &format!("Combo {cname}")),
        "{:?}",
        an2.cable_linear.compressed
    );
}

/// The wizard's ULF problem is badly conditioned (9 displacement equalities
/// with coefficients ~1e-5 fix most of the 16 factors; the cable-force rows
/// are ~1e3).  Rounding noise from the upstream FE solve differs between
/// platforms / toolchains (the Windows and Linux CI runners gave false
/// "infeasible" here while a local build passed), so solve the problem with
/// every objective after relative perturbations of the influence data far
/// above that noise level.
#[test]
fn stayed_wizard_ulf_is_robust_to_round_off_perturbation() {
    let input = CableStayedInput::default();
    let m = cable_stayed_wizard(&input).unwrap();
    let mut p = Project::empty();
    p.load_model("cs".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let def = model.cable().ulf[0].clone();
    let inf = model.ulf_influence(&def, &an.cases).unwrap();
    let bounds: Vec<(Option<f64>, Option<f64>)> = def
        .lower
        .iter()
        .copied()
        .zip(def.upper.iter().copied())
        .collect();
    for eps in [1e-12, 1e-10] {
        for seed in 1u64..=8 {
            let mut st = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            let mut rnd = || {
                st ^= st << 13;
                st ^= st >> 7;
                st ^= st << 17;
                (st >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
            };
            let cons: Vec<UlfConstraint> = inf
                .base
                .iter()
                .zip(&inf.coeffs)
                .zip(&inf.bounds)
                .map(|((b, c), bd)| UlfConstraint {
                    base: b * (1.0 + eps * rnd()),
                    coeffs: c.iter().map(|v| v * (1.0 + eps * rnd())).collect(),
                    bound: *bd,
                })
                .collect();
            for obj in [
                UlfObjective::Square,
                UlfObjective::Linear,
                UlfObjective::MaxAbs,
            ] {
                let s = solve_ulf(obj, &def.weights, &bounds, &cons)
                    .unwrap_or_else(|e| panic!("eps {eps} seed {seed} {obj:?}: {e}"));
                for (i, f) in s.factors.iter().enumerate() {
                    assert!(*f >= 0.0, "eps {eps} seed {seed} {obj:?}: x{i} = {f}");
                }
                // The tests above check the unperturbed responses tightly;
                // here the bounds must hold to the solver tolerance.
                let xn = s.factors.iter().map(|v| v * v).sum::<f64>().sqrt();
                for (c, r) in cons.iter().zip(&s.responses) {
                    let an = c.coeffs.iter().map(|v| v * v).sum::<f64>().sqrt();
                    let tol = 1e-6 * (1.0 + c.base.abs() + an * xn);
                    let ok = match c.bound {
                        UlfBound::Equal(v) => (r - v).abs() <= tol,
                        UlfBound::Upper(v) => *r <= v + tol,
                        UlfBound::Lower(v) => *r >= v - tol,
                        UlfBound::Range(lo, hi) => *r >= lo - tol && *r <= hi + tol,
                    };
                    assert!(ok, "eps {eps} seed {seed} {obj:?}: {r} vs {:?}", c.bound);
                }
            }
        }
    }
}
