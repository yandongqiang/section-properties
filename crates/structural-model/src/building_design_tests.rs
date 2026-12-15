use super::*;
use crate::app_state::Project;
use crate::edit_model::{ComboTerm, LoadCaseId, SupportSpec};
use crate::plate::{PlatePressure, PressureDir};
use crate::properties::{MATERIAL_DB, MaterialId, MaterialProp, SectionShape, UserShape};

fn solve(model: &EditModel) -> AnalysisResult {
    let mut proj = Project::empty();
    proj.load_model("building test".into(), model.clone());
    proj.solve().unwrap();
    proj.analysis.as_ref().unwrap().clone()
}

#[test]
fn default_data_is_skipped_and_old_files_load() {
    let loads = crate::loads::LoadsData::default();
    let json = serde_json::to_string(&loads).unwrap();
    assert!(
        !json.contains("building"),
        "default building data saved: {json}"
    );
    let back: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(back.building.is_default());
    // Round-trip with content, incl. coefficient edits.
    let mut d = BuildingDesignData::default();
    d.coeff_src.axial_ratio_lim_g2 = 0.75;
    d.coeff_plate.punching_k = 0.65;
    d.coeff_frame.beam_factor_braced = 3.5;
    d.src_members.push(SrcMemberParam {
        member: 3,
        k_source: 1,
        ..Default::default()
    });
    d.plates.push(PlateDesignParam {
        plate: 2,
        asx_bot: 800.0,
        ..Default::default()
    });
    d.walls.push(WallParam {
        plate: 2,
        ..Default::default()
    });
    d.punching.push(PunchingParam {
        node: 5,
        fl_override_kn: 500.0,
        ..Default::default()
    });
    let s = serde_json::to_string(&d).unwrap();
    let back: BuildingDesignData = serde_json::from_str(&s).unwrap();
    assert_eq!(back, d);
    // Coefficient mirrors cover every provenance key.
    assert_eq!(
        SrcCoeffMirror::default().fields_mut().len(),
        src_design::Coefficients::provenance().len()
    );
    assert_eq!(
        PlateCoeffMirror::default().fields_mut().len(),
        plate_rc::Coefficients::provenance().len()
    );
    assert_eq!(
        FrameCoeffMirror::default().fields_mut().len(),
        frame_length::Coefficients::provenance().len()
    );
    // Validation rejects bad grades / shapes.
    let bad = BuildingDesignData {
        seismic_grade: 9,
        ..Default::default()
    };
    assert!(bad.validate().is_err());
    let mut bad2 = BuildingDesignData::default();
    bad2.src_members.push(SrcMemberParam {
        member: 1,
        shape_h: 0.0,
        ..Default::default()
    });
    assert!(bad2.validate().is_err());
}

#[test]
fn frame_k_on_demo_frame() {
    let model = building_demo_model();
    // Ground-storey interior column: vertical member at x = 7.5
    // from z = 0 to 3.6.
    let col = model
        .members()
        .iter()
        .find(|m| {
            let (a, b) = (model.node(m.node_i).unwrap(), model.node(m.node_j).unwrap());
            (a.x - 7.5).abs() < 0.01 && a.z.abs() < 0.01 && (b.z - 3.6).abs() < 0.01
        })
        .unwrap();
    let braced = frame_k(&model, col.id, true).unwrap();
    let unbraced = frame_k(&model, col.id, false).unwrap();
    // Fixed base → α huge at i; beams at j → ψx ≈ 2.2 (two beam
    // halves 300×600 C30 vs two columns 400×400 C40).
    assert!(braced.alpha_x[0] > 1e5, "{braced:?}");
    assert!(
        braced.psi_x[1] > 1.5 && braced.psi_x[1] < 3.5,
        "psi_x[j] = {}",
        braced.psi_x[1]
    );
    assert!(
        braced.kx > 0.5 && braced.kx < 1.0,
        "Kx braced {}",
        braced.kx
    );
    assert!(
        unbraced.kx > 1.0 && unbraced.kx < 2.0,
        "Kx unbraced {}",
        unbraced.kx
    );
    assert!(unbraced.kx > braced.kx);
    // Weak plane: no beams in that plane at the joints of the
    // planar frame → ψy ≈ 0, braced Ky from fixed base + pinned top.
    assert!(
        braced.psi_y[1].abs() < 0.05,
        "psi_y[j] = {}",
        braced.psi_y[1]
    );
    assert!(
        braced.ky > 0.65 && braced.ky < 0.75,
        "Ky braced {}",
        braced.ky
    );
}

#[test]
fn src_demo_run() {
    let model = building_demo_model();
    let an = solve(&model);
    let res = run(&model, &an).unwrap();
    // 9 SRC columns + 1 punching column.
    assert_eq!(res.src_members.len(), 9, "warnings: {:?}", res.warnings);
    assert_eq!(res.punching.len(), 1);
    for m in &res.src_members {
        assert!(m.ratio.is_finite() && m.ratio > 0.0, "{m:?}");
        assert!(m.frame_k.is_some(), "k_source=1 must report frame K");
    }
    for kind in [
        SrcCheckKind::EccentricCompression,
        SrcCheckKind::AxialRatio,
        SrcCheckKind::Shear,
        SrcCheckKind::MinReinforcement,
        SrcCheckKind::Detailing,
    ] {
        assert!(
            res.src_rows.iter().any(|r| r.kind == kind),
            "missing {kind:?} rows"
        );
    }
    let p = &res.punching[0];
    assert!(
        p.ratio.is_finite() && p.fl_kn > 0.0 && p.capacity_kn > 0.0,
        "{p:?}"
    );
    let report = res.report_markdown(&model.loads().building);
    assert!(report.contains("SRC"));
    assert!(report.contains("partial"));
    assert!(report.contains("Wood–Armer"));
}

/// 6×6 m slab, 4×4 plates h = 200 C30, centre column below,
/// pressure DL, ULS + quasi combinations.
fn slab_model() -> (EditModel, u32) {
    let mut m = EditModel::new();
    let row = MATERIAL_DB
        .iter()
        .find(|r| r.standard == "GB 50010-2010" && r.grade == "C30")
        .unwrap();
    let mat = m
        .add_material(MaterialProp::from_db(MaterialId(0), row))
        .unwrap();
    let (a, n) = (6.0f64, 4usize);
    let mut ids = vec![vec![NodeId(0); n + 1]; n + 1];
    for (i, row) in ids.iter_mut().enumerate() {
        for (j, id) in row.iter_mut().enumerate() {
            *id = m
                .add_node(a * j as f64 / n as f64, a * i as f64 / n as f64, 3.0)
                .unwrap();
        }
    }
    for i in 0..n {
        for j in 0..n {
            m.add_plate(&[ids[i][j], ids[i][j + 1], ids[i + 1][j + 1], ids[i + 1][j]])
                .unwrap();
        }
    }
    // Perimeter supports + centre column to a fixed base.
    for (i, row) in ids.iter().enumerate() {
        for (j, &id) in row.iter().enumerate() {
            if i == 0 || j == 0 || i == n || j == n {
                m.set_support(id, SupportSpec::pinned()).unwrap();
            }
        }
    }
    let centre = ids[n / 2][n / 2];
    let base = m.add_node(3.0, 3.0, 0.0).unwrap();
    m.set_support(base, SupportSpec::fixed()).unwrap();
    let col = m.add_member(base, centre).unwrap();
    let col_sec = m
        .add_section(
            "C400x400",
            SectionShape::User(UserShape::SolidRect { b: 0.4, h: 0.4 }),
        )
        .unwrap();
    m.assign_properties(&[col], Some(mat), Some(col_sec))
        .unwrap();
    let case = m.active_case().0;
    m.edit_plates(|d| {
        for p in &mut d.plates {
            p.thickness = 0.2;
            p.material = Some(mat.0);
        }
        for p in d.plates.clone() {
            d.pressures.push(PlatePressure {
                plate: p.id,
                case,
                p: -8000.0,
                dir: PressureDir::GlobalZ,
            });
        }
    })
    .unwrap();
    let mk = |m: &mut EditModel, name: &str, factor: f64| {
        let id = m.add_load_combination(name).unwrap();
        m.set_combination_terms(
            id,
            vec![ComboTerm {
                case: LoadCaseId(case),
                factor,
            }],
        )
        .unwrap();
        id.0
    };
    let uls = mk(&mut m, "ULS", 1.3);
    let quasi = mk(&mut m, "Quasi", 1.0);
    let _ = uls;
    m.edit_loads(|l| {
        l.building.combos_quasi = vec![quasi];
        l.building.punching.push(PunchingParam {
            node: centre.0,
            ..Default::default()
        });
        // Wall strip on one plate (row-presence check).
        l.building.walls.push(WallParam {
            plate: 1,
            ..Default::default()
        });
    })
    .unwrap();
    (m, centre.0)
}

#[test]
fn plate_wall_punching_run() {
    let (model, centre) = slab_model();
    let an = solve(&model);
    let res = run(&model, &an).unwrap();
    assert_eq!(res.plates.len(), 16, "warnings: {:?}", res.warnings);
    for p in &res.plates {
        assert!(p.ratio.is_finite() && p.ratio > 0.0, "{p:?}");
        assert!(p.required.asx_bot > 0.0);
    }
    for kind in [
        plate_rc::CheckKind::PlateFlexureXBot,
        plate_rc::CheckKind::PlateFlexureYTop,
        plate_rc::CheckKind::PlateCrack,
        plate_rc::CheckKind::PlateMinReinforcement,
        plate_rc::CheckKind::WallAxialFlexure,
        plate_rc::CheckKind::Punching,
    ] {
        assert!(
            res.plate_rows.iter().any(|r| r.kind == kind),
            "missing {kind:?} rows"
        );
    }
    // Punching Fl from the centre column axial force (auto).
    assert_eq!(res.punching.len(), 1);
    let p = &res.punching[0];
    assert_eq!(p.node, centre);
    assert!(p.fl_kn > 10.0, "auto Fl too small: {p:?}");
    assert!(p.ratio.is_finite() && p.um_mm > 0.0);
}

#[test]
fn concrete_biaxial_and_frame_k_wiring() {
    let mut model = concrete_design::concrete_demo_frame();
    model
        .edit_loads(|l| {
            for p in &mut l.concrete.members {
                p.k_source = 1;
            }
        })
        .unwrap();
    let an = solve(&model);
    let res = concrete_design::run(&model, &an).unwrap();
    assert_eq!(res.members.len(), 21);
    // Biaxial contour rows for compressed members.
    let biaxial: Vec<_> = res
        .rows
        .iter()
        .filter(|r| r.kind == gb::CheckKind::BiaxialCompression)
        .collect();
    assert!(!biaxial.is_empty(), "no biaxial rows");
    assert!(biaxial.iter().all(|r| r.ratio.is_finite() && r.ratio > 0.0));
    // Report mentions the contour method, not "not modelled".
    let report = res.report_markdown(&model.loads().concrete);
    assert!(report.contains("contour"));
}

#[test]
fn plate_demo_run() {
    let model = plate_demo_model();
    let an = solve(&model);
    let res = run(&model, &an).unwrap();
    assert_eq!(res.src_members.len(), 1, "warnings: {:?}", res.warnings);
    assert_eq!(res.plates.len(), 16, "warnings: {:?}", res.warnings);
    assert_eq!(res.punching.len(), 1);
    eprintln!(
        "plate demo: SRC ratio {:.3} · plate max {:.3} · punching {:.3} · NG {}",
        res.src_members[0].ratio,
        res.plates.iter().map(|p| p.ratio).fold(0.0, f64::max),
        res.punching[0].ratio,
        res.n_ng()
    );
    let model = building_demo_model();
    let an = solve(&model);
    let res = run(&model, &an).unwrap();
    eprintln!(
        "building demo: {} SRC max {:.3} · punching {:.3} · NG {}",
        res.src_members.len(),
        res.src_members.iter().map(|m| m.ratio).fold(0.0, f64::max),
        res.punching[0].ratio,
        res.n_ng()
    );
    for m in &res.src_members {
        eprintln!(
            "  SRC {} ratio {:.3} governing {:?} combo {}",
            m.member, m.ratio, m.governing, m.combo
        );
    }
}
