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
    assert!(report.contains("element-chord"), "deflection note EN");
    assert!(report.contains("单元弦线"), "deflection note ZH");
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

/// Quick-wins round: the EC3 demo defaults to the EN 1990
/// 1.35G+1.5Q strength combination (not the LRFD set) and passes;
/// the AISC demo keeps the LRFD set and passes.  (The demo beam
/// flange was widened 200 → 250 mm for this: 1.35G+1.5Q factors
/// this DL/LL split higher than 1.2D+1.6L, so the combination
/// change alone could not clear the old EC3 LTB NGs.)
#[test]
fn demo_ec3_defaults_to_en1990_and_passes() {
    let demo = steel_intl_demo_frame();
    let en = demo
        .combinations()
        .iter()
        .find(|c| c.name == "EN1990-ULS")
        .expect("EN 1990 combination in demo");
    let terms: Vec<(u32, f64)> = en.terms.iter().map(|t| (t.case.0, t.factor)).collect();
    // DL (case 0, incl. self weight) = G, LL (case 1) = Q.
    assert_eq!(terms, vec![(0, 1.35), (1, 1.5)]);
    assert_eq!(demo.loads().steel_intl.combos_uls_ec3, vec![en.id.0]);
    let lrfd: Vec<u32> = demo
        .combinations()
        .iter()
        .filter(|c| c.name.starts_with("LRFD"))
        .map(|c| c.id.0)
        .collect();
    assert_eq!(demo.loads().steel_intl.combos_uls, lrfd);

    // EC3 with only the code switched (the demo scenario): strength
    // roles resolve to the EN 1990 list and every member passes.
    let (model, an) = solve_demo(1, 0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.n_ng(), 0, "EC3 demo NG: {:?}", r.members);
    let max = r.members.iter().map(|m| m.ratio).fold(0.0f64, f64::max);
    assert!(max <= 1.0, "EC3 demo max ratio {max}");
    assert!(
        r.members
            .iter()
            .all(|m| m.combo == "EN1990-ULS" || m.combo == "SLS" || m.combo.is_empty()),
        "EC3 governing combos: {:?}",
        r.members.iter().map(|m| &m.combo).collect::<Vec<_>>()
    );

    // AISC demo unchanged in setup: LRFD roles, all pass.
    let (model, an) = solve_demo(0, 0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.n_ng(), 0, "AISC demo NG: {:?}", r.members);
    assert!(
        r.members.iter().all(|m| !m.combo.starts_with("EN1990")),
        "AISC must not use the EN 1990 combination by default"
    );

    // Backward compatibility: an EC3 project without its own list
    // (saved before combos_uls_ec3 existed) falls back to combos_uls,
    // and the field itself defaults when absent from JSON.
    let mut data = demo.loads().steel_intl.clone();
    data.code = 1;
    data.combos_uls_ec3.clear();
    assert_eq!(data.strength_combos(), data.combos_uls.as_slice());
    let old: SteelIntlData = serde_json::from_str(r#"{"code":1,"combos_uls":[3]}"#).unwrap();
    assert!(old.combos_uls_ec3.is_empty());
    assert_eq!(old.strength_combos(), &[3]);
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
