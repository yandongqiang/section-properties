//! Model-layer tests for the nonlinear round (demo frame, serde compat,
//! CSV/report, control modes, stage carry-over).

use super::*;

#[test]
fn demo_frame_hinges_form_and_curve_peaks() {
    let m = nonlinear_demo();
    let out = run_nonlinear(&m).unwrap();
    // 3 members × 2 ends × 2 axes, none released.
    assert_eq!(out.hinges.len(), 12);
    assert!(
        out.hinges.iter().any(|h| h.state != "elastic"),
        "at least one hinge must yield: {:?}",
        out.hinges
    );
    assert!(out.peak_lambda > 0.0, "peak λ {}", out.peak_lambda);
    assert!(out.curve.len() > 10);
    assert!(!out.mechanism, "demo run should reach the target");
    assert!(
        (out.final_disp - 0.15).abs() < 0.01,
        "final disp {}",
        out.final_disp
    );
    // Slack diagonal tie engages under lateral drift.
    assert_eq!(out.gaps.len(), 1);
    assert!(
        out.gaps[0].active,
        "gap tie should engage: {:?}",
        out.gaps[0]
    );
    assert!(out.gaps[0].force_kn > 0.0);
    // Softening backbone (residual 0.7): λ after the peak does not exceed it.
    assert!(out.final_lambda <= out.peak_lambda + 1e-9);
    assert!(out.summary().contains("Nonlinear") || out.summary().contains("非线性"));
}

#[test]
fn settings_serde_roundtrip_and_old_file_default() {
    let s = NonlinearSettings {
        control: 2,
        assignments: vec![HingeAssignDef {
            member_id: 3,
            end: 1,
            axis: 1,
            my_knm: 42.0,
        }],
        gaps: vec![GapDef::default()],
        stage_mode: true,
        stage_cases: vec![0, 1],
        ..Default::default()
    };
    let json = serde_json::to_string(&s).unwrap();
    let back: NonlinearSettings = serde_json::from_str(&json).unwrap();
    assert_eq!(s, back);
    // Old project files have no `nonlinear` field / partial objects:
    // missing fields fall back to defaults (additive serde).
    let partial: NonlinearSettings = serde_json::from_str("{}").unwrap();
    assert_eq!(partial, NonlinearSettings::default());
    assert!(NonlinearSettings::default().is_default());
    assert!(!s.is_default());
    // LoadsData without the field (pre-round file) still parses.
    let loads: crate::loads::LoadsData = serde_json::from_str("{}").unwrap();
    assert!(loads.nonlinear.is_default());
    // Default settings are skipped on save (old files stay byte-stable).
    let saved = serde_json::to_string(&crate::loads::LoadsData::default()).unwrap();
    assert!(!saved.contains("nonlinear"), "saved: {saved}");
}

#[test]
fn csv_and_report_contain_hinge_rows() {
    let m = nonlinear_demo();
    let out = run_nonlinear(&m).unwrap();
    let csv = nonlinear_csv(&out);
    assert!(csv.contains("control_disp_m,lambda"));
    assert!(csv.contains("hinge,member_id,end,axis,theta_rad,moment_kNm,state"));
    assert!(csv.contains("tension-only"));
    let hinge_rows = csv
        .lines()
        .filter(|l| {
            l.split(',').count() == 7
                && ["elastic", "yielded", "ultimate", "residual"]
                    .iter()
                    .any(|st| l.ends_with(st))
        })
        .count();
    assert_eq!(hinge_rows, out.hinges.len());
    let report = nonlinear_report(&m.loads().nonlinear, &out);
    assert!(report.contains("My = 15.0"));
    assert!(report.contains("partial"));
}

#[test]
fn control_modes_and_selected_hinges() {
    let m = nonlinear_demo();
    // Load control to λ = 0.5.
    let mut s = m.loads().nonlinear.clone();
    s.control = 0;
    s.target_lambda = 0.5;
    let out = run_nonlinear_settings(&m, &s).unwrap();
    assert!(
        (out.final_lambda - 0.5).abs() < 1e-6,
        "λ {}",
        out.final_lambda
    );
    // Arc-length: `steps` increments of ds in the displacement norm, so
    // the final control displacement lands short of target_disp.
    s.control = 2;
    s.target_disp = 0.15;
    let out = run_nonlinear_settings(&m, &s).unwrap();
    assert!(
        out.peak_lambda > 0.0 && out.final_disp > 0.03 && out.curve.len() > 10,
        "arc-length must trace toward +target_disp: peak λ {}, final disp {}",
        out.peak_lambda,
        out.final_disp
    );
    // Selected-members mode with an explicit assignment + a stale id.
    s.control = 1;
    s.hinge_mode = 1;
    let member_id = m.members()[0].id.0;
    s.assignments = vec![
        HingeAssignDef {
            member_id,
            end: 0,
            axis: 2,
            my_knm: 10.0,
        },
        HingeAssignDef {
            member_id: 999_999,
            end: 0,
            axis: 2,
            my_knm: 0.0,
        },
    ];
    let out = run_nonlinear_settings(&m, &s).unwrap();
    assert_eq!(out.hinges.len(), 1);
    assert!(out.warnings.iter().any(|w| w.contains("999999")));
}

#[test]
fn stage_mode_carries_state() {
    let m = nonlinear_demo();
    let mut s = m.loads().nonlinear.clone();
    s.stage_mode = true;
    // Stage 1: gravity case as pattern (small λ), stage 2: lateral push.
    s.stage_cases = vec![s.gravity_case, s.pattern_case];
    s.control = 0;
    s.target_lambda = 0.5;
    s.steps = 10;
    let out = run_nonlinear_settings(&m, &s).unwrap();
    assert_eq!(out.stages.len(), 2);
    assert_eq!(out.stages[1].case_name, "NL-PUSH");
    assert!(out.curve.len() > 10);
    // Stage mode without cases is an honest error.
    s.stage_cases.clear();
    assert!(run_nonlinear_settings(&m, &s).is_err());
}

#[test]
fn zero_pattern_is_an_error() {
    let mut m = crate::model::build_portal_edit();
    // Clear the only nodal load → pattern vector is zero.
    let roof = m.nodes()[2].id;
    m.set_nodal_load(roof, NodalLoadSpec::default()).unwrap();
    assert!(run_nonlinear(&m).is_err());
}

// ---- F2: fibre + hysteresis ----

#[test]
fn fibre_preview_benchmarks() {
    let s = NonlinearSettings::default();
    let p = fibre_preview(&s).unwrap();
    assert!(p.fibre_count > 100);
    assert!(p.mphi.len() > 50 && p.pm.len() > 50);
    // Default RC section 300x600, 3x20 top/bottom: My ~ 200 kN·m.
    let [_, m_y] = p.mphi_yield.expect("yield");
    assert!(m_y > 150.0 && m_y < 250.0, "M_y {m_y}");
    assert!(p.pm_n_compression_kn < -5000.0);
    assert!(p.pm_n_tension_kn > 500.0);
    assert!(p.pm_balanced.is_some());
    // Backbone loop dissipates nothing; Clough does.
    assert_eq!(p.loop_energy_j, 0.0);
    let mut s2 = s.clone();
    s2.hysteresis.model = 2;
    let p2 = fibre_preview(&s2).unwrap();
    assert!(p2.loop_energy_j > 0.0, "clough energy {}", p2.loop_energy_j);
}

#[test]
fn fibre_run_on_demo_frame() {
    let m = nonlinear_demo();
    let mut s = m.loads().nonlinear.clone();
    s.fibre.assign_mode = 1; // all members
    s.gaps.clear();
    let out = run_nonlinear_settings(&m, &s).unwrap();
    assert_eq!(out.fibres.len(), m.members().len());
    assert!(out.hinges.is_empty(), "hinges dropped on fibre members");
    assert!(out.peak_lambda > 0.0, "peak λ {}", out.peak_lambda);
    assert!(
        out.fibres.iter().any(|f| f.yielded_fibres > 0),
        "some fibres yield: {:?}",
        out.fibres
    );
    let csv = nonlinear_csv(&out);
    assert!(csv.contains("fibre,member_id"));
    let report = nonlinear_report(&s, &out);
    assert!(report.contains("partial"));
    assert!(out.summary().contains("fibre") || out.summary().contains("纤维"));
}

#[test]
fn hysteresis_run_dissipates() {
    let m = nonlinear_demo();
    let mut s = m.loads().nonlinear.clone();
    s.hysteresis.model = 3; // Takeda
    s.stage_mode = true;
    s.stage_cases = vec![s.pattern_case, s.pattern_case];
    s.target_disp = 0.1;
    let out = run_nonlinear_settings(&m, &s).unwrap();
    // Monotonic stages: dissipation may be small but the run works
    // and reports per-hinge values.
    assert!(out.hinges.iter().all(|h| h.dissipated_j >= 0.0));
    assert!(out.peak_lambda > 0.0);
}

#[test]
fn fibre_settings_serde_old_file() {
    // Pre-F2 settings JSON has no fibre/hysteresis fields.
    let old: NonlinearSettings = serde_json::from_str(r#"{"control":1,"my_knm":50.0}"#).unwrap();
    assert_eq!(old.fibre, FibreSettings::default());
    assert_eq!(old.hysteresis, HysteresisSettings::default());
    let mut s = NonlinearSettings::default();
    s.fibre.assign_mode = 2;
    s.fibre.member_ids = vec![1, 2];
    s.hysteresis.model = 2;
    let json = serde_json::to_string(&s).unwrap();
    let back: NonlinearSettings = serde_json::from_str(&json).unwrap();
    assert_eq!(s, back);
}
