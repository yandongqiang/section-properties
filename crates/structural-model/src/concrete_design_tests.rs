use super::*;
use crate::app_state::Project;

fn demo_results() -> (EditModel, ConcreteResults) {
    let mut proj = Project::empty();
    proj.load_model("concrete demo".into(), concrete_demo_frame());
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    (model, res)
}

#[test]
fn demo_frame_checks_all_members() {
    let (_m, res) = demo_results();
    // 9 columns + 12 beam halves.
    assert_eq!(res.members.len(), 21, "warnings: {:?}", res.warnings);
    assert_eq!(res.n_skipped, 0);
    for m in &res.members {
        assert!(m.ratio.is_finite() && m.ratio > 0.0, "{m:?}");
        assert!(m.governing.is_some());
    }
    // Strength + serviceability rows present.
    for kind in [
        CheckKind::Shear,
        CheckKind::ShearSection,
        CheckKind::CrackWidth,
        CheckKind::Deflection,
        CheckKind::MinReinforcement,
        CheckKind::EccentricCompression,
    ] {
        assert!(
            res.rows.iter().any(|r| r.kind == kind),
            "missing {kind:?} rows"
        );
    }
    let report = res.report_markdown(&ConcreteDesignData::default());
    assert!(report.contains("GB 50010-2010"));
    assert!(report.contains("not modelled"));
    assert!(report.contains("element-chord"), "deflection note EN");
    assert!(report.contains("单元弦线"), "deflection note ZH");
}

#[test]
fn default_data_is_skipped_and_old_files_load() {
    let data = ConcreteDesignData::default();
    assert!(data.is_default());
    let loads = crate::loads::LoadsData::default();
    let json = serde_json::to_string(&loads).unwrap();
    assert!(
        !json.contains("concrete"),
        "default concrete data saved: {json}"
    );
    // Old file without the field.
    let back: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(back.concrete.is_default());
    // Round-trip with content.
    let mut d = ConcreteDesignData {
        design_mode: true,
        ..Default::default()
    };
    d.members.push(MemberDesignParam {
        member: 3,
        as_bot: 1520.0,
        ..Default::default()
    });
    let s = serde_json::to_string(&d).unwrap();
    let back: ConcreteDesignData = serde_json::from_str(&s).unwrap();
    assert_eq!(back, d);
}

#[test]
fn design_mode_reports_required_reinforcement() {
    let mut model = concrete_demo_frame();
    model
        .edit_loads(|l| {
            l.concrete.design_mode = true;
            for p in &mut l.concrete.members {
                p.design_mode = -1;
            }
        })
        .unwrap();
    let mut proj = Project::empty();
    proj.load_model("concrete demo".into(), model.clone());
    proj.solve().unwrap();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert!(res.members.iter().all(|m| m.required.as_bot > 0.0));
    assert!(res.members.iter().any(|m| m.required.av_s > 0.0));
}

/// Quick-wins round: explicit write-back of design-mode required As.
/// Design itself must not modify parameters; the write overwrites
/// hand-entered As/As', skips check-mode and insufficient members,
/// and keeps a side whose required area is 0.
#[test]
fn apply_required_as_writes_design_members_only() {
    let mut model = concrete_demo_frame();
    model
        .edit_loads(|l| {
            l.concrete.design_mode = true;
            for p in &mut l.concrete.members {
                p.design_mode = -1;
                p.as_bot = 111.0;
                p.as_top = 222.0;
            }
        })
        .unwrap();
    let mut proj = Project::empty();
    proj.load_model("concrete demo".into(), model.clone());
    proj.solve().unwrap();
    let mut res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert!(res.members.iter().all(|m| m.design_mode));
    // Design alone wrote nothing back.
    assert!(
        model
            .loads()
            .concrete
            .members
            .iter()
            .all(|p| p.as_bot == 111.0 && p.as_top == 222.0)
    );
    // One check-mode member, one insufficient, one zero-required side.
    res.members[0].design_mode = false;
    res.members[1].required.insufficient = true;
    res.members[2].required.as_top = 0.0;
    let mut data = model.loads().concrete.clone();
    let out = apply_required_as(&mut data, &res);
    assert_eq!(out.written, res.members.len() - 2);
    assert_eq!(out.skipped_not_design, 1);
    assert_eq!(out.skipped_insufficient, 1);
    for m in &res.members[2..] {
        let p = data.param_for(m.member);
        assert_eq!(p.as_bot, m.required.as_bot, "member {}", m.member);
        if m.required.as_top > 0.0 {
            assert_eq!(p.as_top, m.required.as_top, "member {}", m.member);
        } else {
            assert_eq!(p.as_top, 222.0, "zero-required side keeps hand value");
        }
    }
    // Skipped members keep their hand-entered values.
    for m in &res.members[..2] {
        let p = data.param_for(m.member);
        assert_eq!((p.as_bot, p.as_top), (111.0, 222.0));
    }
}

#[test]
fn validation_and_resolution() {
    let d = ConcreteDesignData {
        rebar: "HRB999".into(),
        ..Default::default()
    };
    assert!(d.validate().is_err());
    let model = concrete_demo_frame();
    let m = &model.members()[0];
    let p = model.loads().concrete.param_for(m.id.0);
    let sec = section_of(&model, m, &p).unwrap();
    assert_eq!(sec.kind, ShapeKind::Rect);
    assert!((sec.b - 400.0).abs() < 1e-9);
    let res = resolve_materials(&model, &model.loads().concrete, m, &p).unwrap();
    assert_eq!(res.concrete, "C40");
    assert_eq!(res.rebar, "HRB400");
    assert!((res.mat.fc - 19.1).abs() < 1e-9);
    let par = member_params(&model.loads().concrete, &p, &sec, 3.6);
    assert!((par.l0x - 4320.0).abs() < 1e-9);
    assert!(par.av_s > 0.5);
}
