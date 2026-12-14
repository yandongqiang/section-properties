use super::*;
use crate::app_state::Project;

fn demo_results() -> (EditModel, CompositeResults) {
    let mut proj = Project::empty();
    proj.load_model("composite demo".into(), composite_demo());
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    (model, res)
}

#[test]
fn demo_girder_checks_all_present_and_sane() {
    let (_m, res) = demo_results();
    assert_eq!(res.members.len(), 6, "warnings: {:?}", res.warnings);
    assert_eq!(res.ends.len(), 12);
    assert_eq!(res.n_skipped, 0);
    assert!(res.warnings.is_empty(), "warnings: {:?}", res.warnings);
    for label in [
        "Steel stress (staged)",
        "Deck stress compression",
        "Deck stress tension",
        "Construction LTB",
        "ULS flexure sagging (partial connection)",
        "ULS flexure hogging",
        "Web shear",
        "Studs required vs provided",
        "Stud spacing / shear flow",
        "Deck longitudinal shear",
        "Fatigue steel bottom fibre",
        "Fatigue stud shear",
    ] {
        assert_eq!(
            res.rows.iter().filter(|r| r.label == label).count(),
            12,
            "missing/short check {label}"
        );
    }
    // Ratios are sane: every check passes except deck tension, where
    // shrinkage (300 ue) + temperature gradient restrained by the
    // steel girder puts ~4.5 MPa tension in the deck soffit at the
    // supports — above f_td, i.e. the deck cracks and rebar crack
    // control (not modelled) governs in practice.  This is the honest
    // demo outcome, not a sign error (midspan deck top stays in
    // compression under sagging).
    for r in &res.rows {
        assert!(r.ratio.is_finite() && r.ratio >= 0.0, "{r:?}");
        if r.label != "Deck stress tension" {
            assert!(r.ratio <= 1.0, "{r:?}");
        } else {
            assert!(r.ratio < 3.0, "{r:?}");
        }
    }
    assert_eq!(res.n_ng(), 6);
    assert!(
        res.members
            .iter()
            .all(|m| m.governing == "Deck stress tension")
    );
    assert_eq!(res.member_ratios().len(), 6);
    // Midspan ends (members 2-j / 3-i, 0-based ids) carry the largest
    // sagging ULS moment and staged steel tension (bottom fibre < 0 in
    // compression-positive convention).
    let mid = res
        .ends
        .iter()
        .max_by(|a, b| a.uls_sagging_moment.total_cmp(&b.uls_sagging_moment))
        .unwrap();
    assert!(mid.uls_sagging_moment > 4.0e9, "{mid:?}");
    assert!(mid.total_stresses.steel_bottom < -50.0, "{mid:?}");
    assert!(mid.total_stresses.deck_top > 0.0, "{mid:?}");
    // Effective width governed by girder spacing (3.0 m) and the stud
    // layout gives full connection (eta clamped at 1).
    assert!((mid.beff - 3000.0).abs() < 1e-9, "{mid:?}");
    assert!((mid.eta - 1.0).abs() < 1e-9, "{mid:?}");
    // Stage moments increase wet > live > superimposed > erection at
    // midspan, all sagging.
    let sm = mid.stage_moments;
    assert!(
        sm[1] > sm[3] && sm[3] > sm[2] && sm[2] > sm[0] && sm[0] > 0.0,
        "{sm:?}"
    );
    let report = res.report_markdown(&CompositeData::default());
    assert!(report.contains("JTG/T D64-01"));
    assert!(report.contains("partial"));
    assert!(report.contains("Staged stresses"));
}

#[test]
fn missing_roles_and_assignments_warn() {
    let mut model = composite_demo();
    model
        .edit_loads(|l| {
            l.composite.combos_live.clear();
            l.composite.combos_uls.clear();
            l.composite.members.retain(|a| a.member < 3);
        })
        .unwrap();
    let mut proj = Project::empty();
    proj.load_model("x".into(), model);
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert_eq!(res.members.len(), 3);
    assert!(
        res.warnings.iter().any(|w| w.contains("'live'")),
        "{:?}",
        res.warnings
    );
    assert!(
        res.warnings.iter().any(|w| w.contains("'ULS'")),
        "{:?}",
        res.warnings
    );
    assert!(
        res.warnings
            .iter()
            .any(|w| w.contains("no composite assignment")),
        "{:?}",
        res.warnings
    );
    // No ULS / fatigue rows without their roles.
    assert!(!res.rows.iter().any(|r| r.label.starts_with("ULS")));
    assert!(!res.rows.iter().any(|r| r.label.starts_with("Fatigue")));
}

#[test]
fn degree_override_and_partial_connection() {
    let mut model = composite_demo();
    model
        .edit_loads(|l| {
            for a in &mut l.composite.members {
                a.degree_override = 0.5;
            }
        })
        .unwrap();
    let mut proj = Project::empty();
    proj.load_model("x".into(), model);
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert!(res.ends.iter().all(|e| (e.eta - 0.5).abs() < 1e-9));
    // Partial connection capacity sits between steel-alone and full.
    let row = res
        .rows
        .iter()
        .find(|r| r.label.starts_with("ULS flexure sagging"))
        .unwrap();
    let get = |k: &str| row.detail.iter().find(|(n, _)| *n == k).unwrap().1;
    assert!(
        get("M_steel_kNm") < row.capacity && row.capacity < get("M_full_kNm"),
        "{row:?}"
    );
}

#[test]
fn default_data_is_skipped_and_old_files_load() {
    let data = CompositeData::default();
    assert!(data.is_default());
    let loads = crate::loads::LoadsData::default();
    let json = serde_json::to_string(&loads).unwrap();
    assert!(
        !json.contains("composite"),
        "default composite saved: {json}"
    );
    let back: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(back.composite.is_default());
    // Non-default round trip through the demo data.
    let d = composite_demo().loads().composite.clone();
    assert!(!d.is_default());
    let s = serde_json::to_string(&d).unwrap();
    let back: CompositeData = serde_json::from_str(&s).unwrap();
    assert_eq!(back, d);
}

#[test]
fn coeff_mirror_round_trip() {
    let c = CompositeCoefficients::default();
    let m = CompositeCoeffMirror::from(c);
    assert_eq!(m.to_crate(), c);
    let mut m2 = m;
    let fields: Vec<&str> = m2.fields_mut().iter().map(|(k, _)| *k).collect();
    for p in CompositeCoefficients::provenance() {
        assert!(fields.contains(&p.key), "missing field {}", p.key);
    }
    assert_eq!(fields.len(), CompositeCoefficients::provenance().len());
}

#[test]
fn validation_rejects_bad_axis_and_section_index() {
    let mut d = CompositeData {
        axis: 3,
        ..Default::default()
    };
    assert!(d.validate().is_err());
    d.axis = 2;
    d.members.push(CompositeAssign {
        member: 1,
        section: 0,
        ..Default::default()
    });
    assert!(d.validate().is_err());
    d.sections.push(CompositeSectionDef::default());
    assert!(d.validate().is_ok());
}
