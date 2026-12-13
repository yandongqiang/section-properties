//! Hand-calculation tests for the analysis round model layer.

use super::*;
use crate::model::build_portal_edit;

fn portal_with_cases() -> EditModel {
    let mut m = build_portal_edit();
    // Default case DL exists; add LL / WL / EQ.
    for name in ["LL", "WL", "EQ"] {
        m.add_load_case(name).unwrap();
    }
    m
}

#[test]
fn gb_auto_combinations_arithmetic() {
    let m = portal_with_cases();
    let combos = generate_combinations(&m);
    let find = |name: &str| combos.iter().find(|c| c.name == name).unwrap();
    // GB-ULS-L: 1.3·DL + 1.5·LL + 1.5·0.6·WL
    let c = find("GB-ULS-L");
    let factor =
        |c: &GeneratedCombo, case: u32| c.terms.iter().find(|(id, _)| *id == case).map(|(_, f)| *f);
    let dl = m.load_cases()[0].id.0;
    let ll = m.load_cases()[1].id.0;
    let wl = m.load_cases()[2].id.0;
    let eq = m.load_cases()[3].id.0;
    assert_eq!(factor(c, dl), Some(1.3));
    assert_eq!(factor(c, ll), Some(1.5));
    assert!((factor(c, wl).unwrap() - 0.9).abs() < 1e-12);
    // GB-SEIS: 1.2·DL + 1.3·EQ + 0.5·LL
    let c = find("GB-SEIS");
    assert_eq!(factor(c, dl), Some(1.2));
    assert_eq!(factor(c, eq), Some(1.3));
    assert_eq!(factor(c, ll), Some(0.5));
    // Applying twice adds nothing the second time.
    let mut m2 = m.clone();
    let n1 = apply_combinations(&mut m2, &combos).unwrap();
    assert_eq!(n1, combos.len());
    assert_eq!(apply_combinations(&mut m2, &combos).unwrap(), 0);
}

#[test]
fn asce_auto_combinations_arithmetic() {
    let mut m = portal_with_cases();
    m.edit_loads(|d| d.analysis_round.auto_combo.code = 1)
        .unwrap();
    let combos = generate_combinations(&m);
    assert_eq!(combos.len(), 7);
    let c5 = combos.iter().find(|c| c.name == "ASCE-LRFD-5").unwrap();
    // 1.2D + 1.0E + 0.5L
    let factors: Vec<f64> = c5.terms.iter().map(|(_, f)| *f).collect();
    assert!(factors.contains(&1.2) && factors.contains(&1.0) && factors.contains(&0.5));
    m.edit_loads(|d| d.analysis_round.auto_combo.code = 2)
        .unwrap();
    assert_eq!(generate_combinations(&m).len(), 8);
}

#[test]
fn wind_storey_forces_hand_calc() {
    // Portal: levels z=0 and z=3; tributary of roof = 1.5 m.
    // μz = max(1, (3/10)^0.3) = 1; wk = 1.0·1.3·1·0.45 kN/m² = 585 N/m²
    // F = 585 × width 12 × 1.5 = 10530 N.
    let m = build_portal_edit();
    let f = wind_storey_forces(&m);
    let roof = f.iter().find(|(z, _)| *z == 3.0).unwrap();
    assert!((roof.1 - 10530.0).abs() < 1e-6, "roof force {}", roof.1);
}

#[test]
fn seismic_elf_hand_calc() {
    let mut m = build_portal_edit();
    // Nodal masses 10000 kg at each roof node; period on the plateau.
    let (n2, n3) = (m.nodes()[2].id.0, m.nodes()[3].id.0);
    m.edit_loads(|d| {
        d.masses = vec![
            crate::loads::NodalMass {
                node: n2,
                m: [10000.0; 6],
            },
            crate::loads::NodalMass {
                node: n3,
                m: [10000.0; 6],
            },
        ];
        d.analysis_round.lateral.period = 0.3; // ≤ Tg = 0.4 → α = αmax
        d.analysis_round.lateral.alpha_max = 0.16;
    })
    .unwrap();
    let (forces, alpha, period) = seismic_storey_forces(&m).unwrap();
    assert!((alpha - 0.16).abs() < 1e-12 && (period - 0.3).abs() < 1e-12);
    // Member self-mass also counts; check ΣF = α·0.85·W instead of an
    // absolute value, with W from nodal_masses.
    let masses = nodal_masses(&m).unwrap();
    let w: f64 = masses.iter().sum::<f64>() * crate::edit_model::GRAVITY;
    let sum: f64 = forces.iter().map(|(_, f)| f).sum();
    assert!(
        (sum - 0.16 * 0.85 * w).abs() < 1e-6 * w,
        "sum {sum} vs {}",
        0.16 * 0.85 * w
    );
    // Base level (H=0) takes no force with k=1.
    assert_eq!(forces[0].1, 0.0);
}

#[test]
fn vehicle_presets_totals() {
    let presets = vehicle_presets();
    let total = |name: &str| -> f64 {
        let p = presets.iter().find(|p| p.name == name).unwrap();
        match &p.kind {
            VehicleKind::UserTruck { axles } => axles.iter().map(|a| a[1]).sum::<f64>() / 1000.0,
            VehicleKind::UserLane { q, .. } => q / 1000.0,
            _ => 0.0,
        }
    };
    assert_eq!(total("HL-93 design truck"), 325.0);
    assert_eq!(total("HL-93 design tandem"), 220.0);
    assert_eq!(total("HL-93 lane load"), 9.3);
    assert_eq!(total("EN LM1 lane 1 tandem"), 600.0);
    assert_eq!(total("EN LM1 lane 1 UDL"), 27.0);
    assert_eq!(total("AS 5100 S1600 lane UDL"), 24.0);
    // Inserting a preset lands in the moving-load library.
    let mut m = build_portal_edit();
    let name = add_vehicle_preset(&mut m, &presets[0]).unwrap();
    assert_eq!(m.loads().moving.vehicles.len(), 1);
    assert_eq!(m.loads().moving.vehicles[0].name, name);
}

#[test]
fn record_parse_and_synthetic() {
    let (dt, a) = parse_record("# header\n0.00, 0.1\n0.02, -0.2\n0.04, 0.3\n", 0.01).unwrap();
    assert!((dt - 0.02).abs() < 1e-12 && a.len() == 3);
    let (dt, a) = parse_record("0.1\n-0.2\n0.3\n", 0.005).unwrap();
    assert!((dt - 0.005).abs() < 1e-12 && a.len() == 3);
    assert!(parse_record("no numbers\n", 0.01).is_err());
    let rec = synthetic_record(0.01, 5.0, 3.0);
    let peak = rec.iter().map(|v| v.abs()).fold(0.0, f64::max);
    assert!((peak - 3.0).abs() < 1e-9);
    assert_eq!(rec.len(), 501);
}

#[test]
fn runners_on_portal() {
    let mut m = build_portal_edit();
    m.edit_loads(|d| {
        d.analysis_round.th.duration = 2.0;
        d.analysis_round.harmonic.n_freq = 50;
        d.analysis_round.pushover.target_disp = 0.05;
        d.analysis_round.pushover.steps = 20;
    })
    .unwrap();
    match run_time_history(&m, None).unwrap() {
        AnalysisRoundOutput::TimeHistory { result, .. } => {
            assert_eq!(result.times.len(), 201);
            assert!(result.peak_disp > 0.0);
            let csv = th_csv(&result, 2, 0);
            assert_eq!(csv.lines().count(), 202);
        }
        _ => panic!("wrong output"),
    }
    m.edit_loads(|d| d.analysis_round.th.method = 1).unwrap();
    assert!(run_time_history(&m, None).is_ok());
    match run_harmonic(&m).unwrap() {
        AnalysisRoundOutput::Harmonic { result, .. } => {
            assert_eq!(result.freqs_hz.len(), 50);
            assert!(result.peak.iter().all(|p| p.is_finite()));
        }
        _ => panic!("wrong output"),
    }
    match run_pushover(&m).unwrap() {
        AnalysisRoundOutput::Pushover { result, .. } => {
            assert!(result.peak_shear > 0.0);
            assert!(!result.curve.is_empty());
            let csv = pushover_csv(&result);
            assert!(csv.contains("control_disp_m"));
        }
        _ => panic!("wrong output"),
    }
}

#[test]
fn lateral_case_generation() {
    let mut m = build_portal_edit();
    let name = generate_lateral_case(&mut m).unwrap();
    assert_eq!(name, "WIND-GEN");
    assert!(m.load_cases().iter().any(|c| c.name == "WIND-GEN"));
    // Roof nodes carry the wind force in +X.
    let loads = m.nodal_loads();
    assert!(loads.iter().any(|(_, l)| l.fx > 0.0));
}
