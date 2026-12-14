use super::*;
use crate::app_state::Project;

#[test]
fn demo_frame_designs_end_to_end() {
    let m = steel_demo_frame();
    let mut p = Project::empty();
    p.load_model("steel demo".into(), m);
    p.solve().unwrap();
    let model = p.model.as_ref().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let r = run(model, an).unwrap();
    // 9 columns + 12 beam segments.
    assert_eq!(r.members.len(), 21, "warnings: {:?}", r.warnings);
    assert_eq!(r.n_skipped, 0);
    for mem in &r.members {
        assert_eq!(mem.grade, "Q345");
        assert!(
            mem.ratio > 0.0 && mem.ratio < 3.0,
            "member {} ratio {}",
            mem.member,
            mem.ratio
        );
        assert!(mem.governing.is_some());
    }
    // Every member has the core rows; beams get deflection from SLS.
    let kinds: Vec<CheckKind> = r.rows.iter().map(|x| x.kind).collect();
    for k in [
        CheckKind::AxialStability,
        CheckKind::BendingStrength,
        CheckKind::ShearStrength,
        CheckKind::CombinedInPlane,
        CheckKind::CombinedOutPlane,
        CheckKind::Slenderness,
        CheckKind::Deflection,
    ] {
        assert!(kinds.contains(&k), "missing {k:?}");
    }
    let ratios = r.member_ratios();
    assert_eq!(ratios.len(), 21);
    let report = r.report_markdown(&model.loads().steel);
    assert!(report.contains("GB 50017-2017"));
    assert!(report.contains("Q345"));
    assert!(report.contains("element-chord"), "deflection note EN");
    assert!(report.contains("单元弦线"), "deflection note ZH");
}

#[test]
fn default_data_not_serialized_and_round_trips() {
    let m = EditModel::new();
    let json = serde_json::to_string(m.loads()).unwrap();
    assert!(
        !json.contains("\"steel\""),
        "default steel data must be skipped"
    );
    let demo = steel_demo_frame();
    let json = serde_json::to_string(demo.loads()).unwrap();
    assert!(json.contains("\"steel\""));
    let back: crate::loads::LoadsData = serde_json::from_str(&json).unwrap();
    assert_eq!(back.steel, demo.loads().steel);
    // Old project files (no steel field) load with defaults.
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.steel.is_default());
}

#[test]
fn grade_resolution_and_overrides() {
    let m = steel_demo_frame();
    let member = m.members()[0].clone();
    let (sec, _) = section_props(&m, &member).unwrap();
    // H400 column: A = 8192 mm², GB Ix = member Iy.
    assert!((sec.a - 8192.0).abs() < 1.0);
    assert_eq!(sec.kind, ShapeKind::I);
    let gr = resolve_grade(&m, &m.loads().steel, &member, sec.dims.t_max()).unwrap();
    assert_eq!(gr.grade_name, "Q345");
    assert_eq!(gr.f, 305.0); // tf = 13 mm band
    assert_eq!(gr.fv, 175.0);
    // Override f.
    let mut data = m.loads().steel.clone();
    data.grades.push(GradeOverride {
        material: member.material.unwrap().0,
        grade: "Q235".into(),
        f: 200.0,
        fv: 0.0,
        fy: 0.0,
    });
    let gr2 = resolve_grade(&m, &data, &member, 13.0).unwrap();
    assert_eq!(gr2.grade_name, "Q235");
    assert_eq!(gr2.f, 200.0);
    assert_eq!(gr2.fv, 125.0);
}

#[test]
fn excluded_and_nonsteel_members_skipped() {
    let mut m = steel_demo_frame();
    let first = m.members()[0].id.0;
    m.edit_loads(|l| {
        // The demo already carries a parameter row for columns; edit it
        // in place (param_for returns the first matching row).
        if let Some(p) = l.steel.members.iter_mut().find(|p| p.member == first) {
            p.exclude = true;
        } else {
            l.steel.members.push(MemberDesignParam {
                member: first,
                exclude: true,
                ..Default::default()
            });
        }
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("steel demo".into(), m);
    p.solve().unwrap();
    let r = run(p.model.as_ref().unwrap(), p.analysis.as_ref().unwrap()).unwrap();
    assert_eq!(r.members.len(), 20);
    assert_eq!(r.n_skipped, 1);
}

#[test]
fn member_forces_midspan_uniform_load() {
    // Simply supported beam, uniform load: end moments 0, midspan
    // moment wL²/8 via reconstruction.
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(6.0, 0.0, 0.0).unwrap();
    let mem = m.add_member(a, b).unwrap();
    // Pinned + torsion (Rx) restrained at a, else the beam's torsional
    // DOF is a mechanism.
    m.set_support(
        a,
        crate::edit_model::SupportSpec::custom([
            Some(0.0),
            Some(0.0),
            Some(0.0),
            Some(0.0),
            None,
            None,
        ]),
    )
    .unwrap();
    m.set_support(b, crate::edit_model::SupportSpec::pinned())
        .unwrap();
    m.set_member_uniform_load(
        mem,
        crate::edit_model::MemberUniformLoad3D::new(0.0, 0.0, -10e3),
    )
    .unwrap();
    let combo = m.add_load_combination("ULS").unwrap();
    m.set_combination_terms(
        combo,
        vec![crate::edit_model::ComboTerm {
            case: crate::edit_model::LoadCaseId(0),
            factor: 1.0,
        }],
    )
    .unwrap();
    let mut p = Project::empty();
    p.load_model("beam".into(), m);
    p.solve().unwrap();
    let an = p.analysis.as_ref().unwrap();
    let r = &an.combinations[0].result;
    let f = member_forces(r, 0, 6.0);
    // wL²/8 = 10·36/8 = 45 kN·m sagging.
    assert!(
        (f[1].mx / 1e6 - 45.0).abs() < 0.5,
        "mid Mx = {}",
        f[1].mx / 1e6
    );
    assert!(f[0].mx.abs() < 1e3 && f[2].mx.abs() < 1e3);
    // Shear at ends ±wL/2 = ±30 kN.
    assert!((f[0].v.abs() - 30e3).abs() < 100.0);
    // Deflection ratio: 5wL⁴/(384EI) with default section — just > 0.
    let dr = deflection_ratio(r, 0, 6.0).unwrap();
    assert!(dr > 0.0);
}
