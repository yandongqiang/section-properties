use super::*;
use crate::app_state::Project;

fn solve_demo(code: u8) -> (EditModel, AnalysisResult) {
    let mut m = timber_demo_frame();
    if code == 1 {
        // EC5: point the material grade override at C24.
        m.edit_loads(|l| {
            l.timber.code = 1;
            for g in &mut l.timber.grades {
                g.grade = "C24".into();
            }
        })
        .unwrap();
    }
    let mut p = Project::empty();
    p.load_model("timber demo".into(), m);
    p.solve().unwrap();
    (p.model.unwrap(), p.analysis.unwrap())
}

#[test]
fn demo_frame_gb_end_to_end() {
    let (model, an) = solve_demo(0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.members.len(), 14, "warnings: {:?}", r.warnings);
    assert_eq!(r.n_skipped, 0);
    for mem in &r.members {
        assert_eq!(mem.grade, "TC13");
        assert!(
            mem.ratio > 0.0 && mem.ratio < 3.0,
            "member {} ratio {}",
            mem.member,
            mem.ratio
        );
    }
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    for k in [
        "gb50005.bending",
        "gb50005.shear",
        "gb50005.combined_compression",
        "gb50005.slenderness",
        "gb50005.deflection",
    ] {
        assert!(kinds.contains(&k), "missing {k}: {kinds:?}");
    }
    let report = r.report_markdown(&model.loads().timber);
    assert!(report.contains("GB 50005-2017"));
    assert!(report.contains("partial"));
    assert!(report.contains("element-chord"), "deflection note EN");
    assert!(report.contains("单元弦线"), "deflection note ZH");
    // Ratio map groups are populated.
    assert!(!r.member_ratios_for(None).is_empty());
    assert!(!r.member_ratios_for(Some(2)).is_empty());
}

#[test]
fn demo_frame_ec5_end_to_end() {
    let (model, an) = solve_demo(1);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.members.len(), 14, "warnings: {:?}", r.warnings);
    for mem in &r.members {
        assert_eq!(mem.grade, "C24");
    }
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    for k in ["ec5.bending", "ec5.shear", "ec5.deflection"] {
        assert!(kinds.contains(&k), "missing {k}: {kinds:?}");
    }
    // kmod resolution: SC1 medium-term = 0.80, kdef creep multiplier.
    let data = &model.loads().timber;
    assert_eq!(data.kmod(), 0.80);
    assert!((data.creep_multiplier() - 1.6).abs() < 1e-9);
    let report = r.report_markdown(data);
    assert!(report.contains("EN 1995-1-1"));
    assert!(report.contains("kmod = 0.80"));
}

#[test]
fn persistence_round_trip_and_defaults() {
    let m = timber_demo_frame();
    assert!(!m.loads().timber.is_default());
    let json = serde_json::to_string(m.loads()).unwrap();
    let back: crate::loads::LoadsData = serde_json::from_str(&json).unwrap();
    assert_eq!(back.timber, m.loads().timber);
    // Old project files without the timber field load with defaults.
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.timber.is_default());
}
