use super::*;
use crate::app_state::Project;
use crate::steel_intl_design::steel_intl_demo_frame;

fn solve_demo(code: u8) -> (EditModel, AnalysisResult) {
    let mut m = steel_intl_demo_frame();
    let members: Vec<u32> = m.members().iter().map(|x| x.id.0).collect();
    let uls: Vec<u32> = m
        .combinations()
        .iter()
        .filter(|c| c.name.starts_with("LRFD"))
        .map(|c| c.id.0)
        .collect();
    m.edit_loads(|l| {
        l.connections.code = code;
        l.connections.combos_uls = uls;
        add_default_connections(&mut l.connections, &members);
        // Alternate friction-bolt connections on every second member
        // end so both kinds are exercised.
        for (k, c) in l.connections.connections.iter_mut().enumerate() {
            if k % 2 == 1 {
                c.kind = 3; // friction bolts
                c.bolt_grade = if code == 1 {
                    "Group 120 (A325)".into()
                } else {
                    "10.9".into()
                };
            } else if code == 1 {
                c.bolt_grade = "Group 120 (A325)".into();
                c.steel_grade = "A992".into();
            }
        }
    })
    .unwrap();
    let mut p = Project::empty();
    p.load_model("connection demo".into(), m);
    p.solve().unwrap();
    (p.model.unwrap(), p.analysis.unwrap())
}

#[test]
fn demo_frame_gb_connections_end_to_end() {
    let (model, an) = solve_demo(0);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.connections.len(), 42, "warnings: {:?}", r.warnings);
    assert_eq!(r.n_skipped, 0);
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    assert!(kinds.contains(&"gb.conn.fillet"), "{kinds:?}");
    assert!(kinds.contains(&"gb.conn.friction_slip"), "{kinds:?}");
    for c in &r.connections {
        assert!(c.ratio >= 0.0 && c.ratio.is_finite(), "{c:?}");
    }
    assert!(!r.member_ratios().is_empty());
    let report = r.report_markdown(&model.loads().connections);
    assert!(report.contains("GB 50017-2017"));
    assert!(report.contains("Seismic connection detailing is deferred"));
}

#[test]
fn demo_frame_aisc_connections_end_to_end() {
    let (model, an) = solve_demo(1);
    let r = run(&model, &an).unwrap();
    assert_eq!(r.connections.len(), 42);
    let kinds: Vec<&str> = r.rows.iter().map(|x| x.kind).collect();
    assert!(kinds.contains(&"aisc.conn.fillet"), "{kinds:?}");
    // Friction kind under AISC is checked as bearing-type bolts.
    assert!(kinds.contains(&"aisc.conn.bolt_shear"), "{kinds:?}");
    let report = r.report_markdown(&model.loads().connections);
    assert!(report.contains("AISC 360"));
}

#[test]
fn empty_and_persistence() {
    let (model, an) = solve_demo(0);
    let mut m2 = model.clone();
    m2.edit_loads(|l| l.connections.connections.clear())
        .unwrap();
    let r = run(&m2, &an).unwrap();
    assert!(r.connections.is_empty());
    assert!(!r.warnings.is_empty());
    let json = serde_json::to_string(model.loads()).unwrap();
    let back: crate::loads::LoadsData = serde_json::from_str(&json).unwrap();
    assert_eq!(back.connections, model.loads().connections);
    let old: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(old.connections.is_default());
}
