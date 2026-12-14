use super::*;
use crate::app_state::Project;

fn demo_results() -> (EditModel, SeismicResults) {
    let mut proj = Project::empty();
    proj.load_model("seismic demo".into(), seismic_demo_frame());
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    (model, res)
}

#[test]
fn demo_frame_global_and_member_checks() {
    let (_m, res) = demo_results();
    // 7度 frame, height 10.8 m → grade 3; αmax/Tg/ζ resolved.
    assert_eq!(res.grade, 3);
    assert!((res.height - 10.8).abs() < 1e-9);
    assert_eq!(res.storeys, 3);
    assert!((res.alpha_max_freq - 0.08).abs() < 1e-12);
    assert!((res.tg_freq - 0.40).abs() < 1e-12);
    assert!((res.zeta - 0.05).abs() < 1e-12);
    // 9 columns + 12 beam halves, all concrete.
    assert_eq!(res.members.len(), 21, "warnings: {:?}", res.warnings);
    assert_eq!(res.n_skipped, 0);
    for label in [
        "Inter-storey drift X",
        "Minimum seismic shear coefficient",
        "Elastoplastic drift (rare earthquake)",
    ] {
        assert!(
            res.global_rows.iter().any(|r| r.label == label),
            "missing global {label}: {:?}",
            res.global_rows.iter().map(|r| r.label).collect::<Vec<_>>()
        );
    }
    // Rare drift demand 1/80 vs frame limit 1/50 → ratio 0.625.
    let rare = res
        .global_rows
        .iter()
        .find(|r| r.label.starts_with("Elastoplastic"))
        .unwrap();
    assert!((rare.ratio - 0.625).abs() < 1e-9, "{rare:?}");
    for label in [
        "Axial compression ratio",
        "Stirrup spacing (densified zone)",
        "Stirrup volumetric ratio",
        "Beam longitudinal ratio (max)",
        "Beam compression-zone height ratio",
        "Column longitudinal ratio (min)",
        "Joint core shear",
    ] {
        assert!(
            res.rows.iter().any(|r| r.label == label),
            "missing member check {label}"
        );
    }
    // Capacity-design adjusted forces: columns ηc=1.3 (grade 3).
    let col = res.members.iter().find(|m| m.role == "column").unwrap();
    assert!(col.adj_moment > 0.0 && col.adj_shear > 0.0);
    let report = res.report_markdown(&SeismicData::default());
    assert!(report.contains("GB 50011-2010"));
    assert!(report.contains("partial"));
    assert!(report.contains("Global checks"));
}

#[test]
fn grade_override_and_intensity_change() {
    let mut model = seismic_demo_frame();
    model
        .edit_loads(|l| {
            l.seismic.intensity = 3; // 8度 0.20g
            l.seismic.grade = 1;
        })
        .unwrap();
    let mut proj = Project::empty();
    proj.load_model("x".into(), model);
    proj.solve().unwrap();
    let model = proj.model.as_ref().unwrap().clone();
    let res = run(&model, proj.analysis.as_ref().unwrap()).unwrap();
    assert_eq!(res.grade, 1);
    assert!((res.alpha_max_freq - 0.16).abs() < 1e-12);
    // Grade-1 column stirrup diameter minimum is 10 mm; demo uses the
    // concrete default 8 mm → NG row ratio 10/8.
    let dia = res
        .rows
        .iter()
        .find(|r| r.label == "Stirrup diameter")
        .unwrap();
    assert!((dia.ratio - 1.25).abs() < 1e-9, "{dia:?}");
}

#[test]
fn default_data_is_skipped_and_old_files_load() {
    let data = SeismicData::default();
    assert!(data.is_default());
    let loads = crate::loads::LoadsData::default();
    let json = serde_json::to_string(&loads).unwrap();
    assert!(!json.contains("seismic"), "default seismic saved: {json}");
    let back: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(back.seismic.is_default());
    let mut d = SeismicData {
        intensity: 4,
        grade: 2,
        ..Default::default()
    };
    d.members.push(SeismicMemberParam {
        member: 5,
        role: 2,
        corner: true,
        ..Default::default()
    });
    let s = serde_json::to_string(&d).unwrap();
    let back: SeismicData = serde_json::from_str(&s).unwrap();
    assert_eq!(back, d);
}

#[test]
fn coeff_mirror_round_trip() {
    let c = Coefficients::default();
    let m = SeismicCoeffMirror::from(c);
    assert_eq!(m.to_crate(), c);
    // Every provenance key is a mirror field.
    let mut m2 = m;
    let fields: Vec<&str> = m2.fields_mut().iter().map(|(k, _)| *k).collect();
    for p in Coefficients::provenance() {
        assert!(fields.contains(&p.key), "missing field {}", p.key);
    }
    assert_eq!(fields.len(), Coefficients::provenance().len());
}
