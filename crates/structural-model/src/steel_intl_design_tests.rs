use super::*;
use crate::app_state::Project;

fn solve_demo(code: u8, method: u8) -> (EditModel, AnalysisResult) {
    let mut m = steel_intl_demo_frame();
    m.edit_loads(|l| {
        l.steel_intl.code = code;
        l.steel_intl.method = method;
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("steel intl demo".into(), m);
    p.solve().unwrap();
    (p.model.unwrap(), p.analysis.unwrap())
}

#[test]
fn demo_frame_aisc_lrfd_end_to_end() {
    let (model, an) = solve_demo(0, 0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.members.len(), 21, "warnings: {:?}", r.warnings);
    assert_eq!(r.n_skipped, 0);
    for mem in &r.members {
        assert_eq!(mem.grade, "A992");
        assert!(
            mem.ratio > 0.0 && mem.ratio < 3.0,
            "member {} ratio {}",
            mem.member,
            mem.ratio
        );
    }
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    for k in [
        "aisc.compression",
        "aisc.flexure_major",
        "aisc.shear_major",
        "aisc.combined",
        "aisc.slenderness",
        "aisc.deflection",
    ] {
        assert!(kinds.contains(&k), "missing {k}: {kinds:?}");
    }
    let report = r.report_markdown(&model.loads().steel_intl);
    assert!(report.contains("ANSI/AISC 360-22"));
    assert!(report.contains("LRFD and ASD use different"));
}

#[test]
fn demo_frame_aisc_asd_and_ec3() {
    // ASD with the ASD combinations selected as strength roles.
    let mut m = steel_intl_demo_frame();
    let asd_ids: Vec<u32> = m
        .combinations()
        .iter()
        .filter(|c| c.name.starts_with("ASD"))
        .map(|c| c.id.0)
        .collect();
    m.edit_loads(|l| {
        l.steel_intl.method = 1;
        l.steel_intl.combos_uls = asd_ids;
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("asd".into(), m);
    p.solve().unwrap();
    let r = run(p.model.as_ref().unwrap(), p.analysis.as_ref().unwrap()).unwrap();
    assert_eq!(r.method_label, "ASD");
    assert_eq!(r.members.len(), 21);

    // EC3 on the same frame (grade resolves nearest by fy → S355).
    let (model, an) = solve_demo(1, 0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.members.len(), 21, "warnings: {:?}", r.warnings);
    for mem in &r.members {
        assert_eq!(mem.grade, "S355");
        assert!(mem.ratio > 0.0 && mem.ratio < 3.0);
    }
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    for k in [
        "ec3.buckling",
        "ec3.ltb",
        "ec3.shear",
        "ec3.combined_member",
        "ec3.deflection",
    ] {
        assert!(kinds.contains(&k), "missing {k}: {kinds:?}");
    }
    let report = r.report_markdown(&model.loads().steel_intl);
    assert!(report.contains("EN 1993-1-1"));
    assert!(report.contains("Annex B Method 2"));
}

#[test]
fn default_data_not_serialized_and_round_trips() {
    let m = EditModel::new();
    let json = serde_json::to_string(m.loads()).unwrap();
    assert!(
        !json.contains("\"steel_intl\""),
        "default steel_intl data must be skipped"
    );
    let demo = steel_intl_demo_frame();
    let json = serde_json::to_string(demo.loads()).unwrap();
    assert!(json.contains("\"steel_intl\""));
    let back: crate::loads::LoadsData = serde_json::from_str(&json).unwrap();
    assert_eq!(back.steel_intl, demo.loads().steel_intl);
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.steel_intl.is_default());
}

#[test]
fn grade_resolution_and_section_values() {
    let m = steel_intl_demo_frame();
    let member = m.members()[0].clone();
    let (sec, _) = member_section(&m, &member).unwrap();
    assert!((sec.a - 8192.0).abs() < 1.0);
    // Zx of H400×200×8×13 = 1 285 952 mm³.
    assert!((sec.z_major - 1_285_952.0).abs() < 1.0, "{}", sec.z_major);
    assert!(sec.j > 0.0 && sec.cw > 0.0);
    let gr = resolve_grade(&m, &m.loads().steel_intl, &member, sec.dims.t_max()).unwrap();
    assert_eq!(gr.grade_name, "A992");
    assert_eq!(gr.fy, 344.7);
    // EC3 override to S460 with fy override.
    let mut data = m.loads().steel_intl.clone();
    data.code = 1;
    data.grades.push(IntlGradeOverride {
        material: member.material.unwrap().0,
        grade: "S460".into(),
        fy: 450.0,
        fu: 0.0,
    });
    let gr = resolve_grade(&m, &data, &member, 13.0).unwrap();
    assert_eq!(gr.grade_name, "S460");
    assert_eq!(gr.fy, 450.0);
    assert_eq!(gr.fu, 540.0);
}
