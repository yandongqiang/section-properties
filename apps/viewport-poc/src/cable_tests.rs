//! P10 app-level tests: cable elements in the frame model, pretension
//! loads, nonlinear cases, ULF, wizards, persistence.

use super::*;
use crate::app_state::Project;

fn two_point_cable(kind: u8, value: f64) -> (EditModel, MemberId) {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(100.0, 0.0, 0.0).unwrap();
    let e = m.add_member(a, b).unwrap();
    m.set_member_section(e, 1.95e11, 7.5e10, 5.0e-3, 1e-9, 1e-9, 1e-9).unwrap();
    m.set_member_density(e, 8000.0).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    m.set_support(b, SupportSpec::fixed()).unwrap();
    m.edit_loads(|l| l.cable.elements.push(CableDef { member: e.0, kind, value, ernst: true })).unwrap();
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
    assert!(m.cable_linear_modulus(m.member(e).unwrap(), m.cable().element(e.0).unwrap()) < 1.95e11);
}

#[test]
fn pretension_load_gives_its_force_between_fixed_ends() {
    let (mut m, e) = two_point_cable(0, 1.0e6);
    let pt = m.add_load_case("PT").unwrap();
    m.edit_loads(|l| l.cable.pretensions.push(PretensionLoad { case: pt.0, member: e.0, force: 5.0e5 })).unwrap();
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
    assert!((c.cables[0].3 - 4.0e5).abs() < 1e-6 * 4.0e5, "H {}", c.cables[0].3);
    assert!((c.result.reactions[0] + 4.0e5).abs() < 1e-3 * 4.0e5, "Rx {}", c.result.reactions[0]);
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
    for (c, (n, v, _)) in def.constraints.iter().zip(&out.responses) {
        match c.bound {
            0 => assert!(v.abs() <= 1e-9, "{n}: {v}"),
            2 => assert!(*v >= c.v1 * (1.0 - 1e-9), "{n}: {v}"),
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
    let cr = an2.combinations.iter().find(|c| c.combination == combo).unwrap();
    let model2 = p2.model.as_ref().unwrap();
    for c in &def.constraints {
        let v = model2.ulf_response(&cr.result, c).unwrap();
        match c.bound {
            0 => assert!(v.abs() <= 1e-8, "{}: {v}", c.name),
            2 => assert!(v >= c.v1 * (1.0 - 1e-8), "{}: {v}", c.name),
            _ => assert!(v.abs() <= input.ulf_side_tolerance + 1e-8, "{}: {v}", c.name),
        }
    }
    // Cable forces: tension in every cable under the ULF combination.
    for d in &model2.cable().elements {
        let mi = model2.member_index(MemberId(d.member)).unwrap();
        let f = cr.result.member_end_forces[mi];
        assert!(0.5 * (f[6] - f[0]) > 0.0, "cable {} in compression", d.member);
    }
    eprintln!("ULF factors {:?}", out.factors);
}

#[test]
fn cable_stayed_wizard_harp_and_stages_run() {
    let input = CableStayedInput { layout: 1, cables: 3, stages: true, ..Default::default() };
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
    let main: Vec<f64> = c.cables.iter().filter(|x| x.3 > 0.5 * h).map(|x| x.3).collect();
    let hmax = main.iter().copied().fold(0.0, f64::max);
    assert!((hmax - h).abs() / h < 0.03, "H {hmax} vs form {h}");
    // Deck stays close to its geometry (initial equilibrium state).
    let deck_dy = m
        .nodes()
        .iter()
        .enumerate()
        .filter(|(_, n)| n.y.abs() < 1e-9 && n.x > 0.0 && n.x < input.main_span)
        .map(|(i, _)| c.result.displacements[i * 6 + 1].abs())
        .fold(0.0, f64::max);
    eprintln!("suspension: H form {h:.4e}, H NL {hmax:.4e}, max deck |dy| {deck_dy:.4} m");
    assert!(deck_dy < input.main_span / 500.0, "deck moves {deck_dy} m");
}

#[test]
fn cable_data_round_trips_and_old_files_have_none() {
    let m = cable_stayed_wizard(&CableStayedInput { cables: 2, ..Default::default() }).unwrap();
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
            let fm = m.to_frame_model_for_case(case.id).map_err(|e| e.message()).unwrap();
            let s = FrameSolver3D::from_model_with_axial(&fm, None).unwrap();
            s.solve().unwrap_or_else(|e| panic!("model {k} case {}: {e}", case.name));
        }
    }
}
