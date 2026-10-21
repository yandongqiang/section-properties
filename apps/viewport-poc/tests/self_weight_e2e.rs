//! Self weight of **shells and solids** through the app's mapping.
//!
//! The core behaviour is gated in
//! `structural-analysis/tests/self_weight_shells_solids.rs`; these two tests
//! check the **app layer**:
//!
//! 1. `self_weight_includes_shells_and_solids` — the `self_weight` flag adds
//!    ρ·g·t to shells (along gravity, not along the normal) and ρ·g to solids,
//!    and the prepared (pre-factored) path sees exactly the same loads.
//! 2. `zero_density_elements_are_excluded_and_reported` — an element whose
//!    material has no density contributes nothing and is listed by
//!    `EditModel::self_weight_warnings`.

use structural_analysis::FrameSolver3D;
use viewport_poc::edit_model::{EditModel, SupportSpec};

const G: f64 = 9.806_65;
const RHO_STEEL: f64 = 7850.0;
const RHO_CONCRETE: f64 = 2500.0;
const RHO_SOLID: f64 = 2000.0;

fn reaction_sum(result: &structural_analysis::FrameAnalysisResult3D) -> [f64; 3] {
    let mut sum = [0.0_f64; 3];
    for i in 0..result.n_nodes {
        for k in 0..3 {
            sum[k] += result.reactions[6 * i + k];
        }
    }
    sum
}

/// A vertical wall, a unit solid cube and a cantilever member, far apart but
/// solved as one model.  The active case has self weight enabled.
fn mixed_model() -> EditModel {
    let mut m = EditModel::new();
    let wall_material = m
        .add_material("Concrete", 30e9, 12.5e9, RHO_CONCRETE)
        .unwrap();
    let solid_material = m.add_material("Stone", 30e9, 12.5e9, RHO_SOLID).unwrap();

    // Wall: 2 m × 2 m in the X–Y plane (normal ±Z), thickness 0.2 m.
    let s = [
        m.add_node(0.0, 0.0, 0.0).unwrap(),
        m.add_node(2.0, 0.0, 0.0).unwrap(),
        m.add_node(2.0, 2.0, 0.0).unwrap(),
        m.add_node(0.0, 2.0, 0.0).unwrap(),
    ];
    m.add_shell(s, Some(wall_material), 0.2).unwrap();
    for n in s {
        m.set_support(n, SupportSpec::fixed()).unwrap();
    }

    // Steel cantilever along +X, fixed at its base.
    let a = m.add_node(10.0, 0.0, 0.0).unwrap();
    let b = m.add_node(13.0, 0.0, 0.0).unwrap();
    m.add_member(a, b).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    // A member with no material uses the default section/density; pin the
    // density to the steel value so the expected total is exact.
    let member = m.members()[0].id;
    m.set_member_density(member, RHO_STEEL).unwrap();

    // Unit cube, pinned bottom face.
    let c = [
        m.add_node(20.0, 0.0, 0.0).unwrap(),
        m.add_node(21.0, 0.0, 0.0).unwrap(),
        m.add_node(21.0, 1.0, 0.0).unwrap(),
        m.add_node(20.0, 1.0, 0.0).unwrap(),
        m.add_node(20.0, 0.0, 1.0).unwrap(),
        m.add_node(21.0, 0.0, 1.0).unwrap(),
        m.add_node(21.0, 1.0, 1.0).unwrap(),
        m.add_node(20.0, 1.0, 1.0).unwrap(),
    ];
    m.add_solid_hex8(c, Some(solid_material)).unwrap();
    for n in c[..4].iter() {
        m.set_support(*n, SupportSpec::pinned()).unwrap();
    }

    let case = m.load_cases()[0].id;
    m.set_case_self_weight(case, true).unwrap();
    m
}

#[test]
fn self_weight_includes_shells_and_solids() {
    let model = mixed_model();
    let case = model.load_cases()[0].id;

    let frame = model.to_frame_model_for_case(case).unwrap();
    let direct = FrameSolver3D::from_model(&frame).unwrap().solve().unwrap();

    let member = model.members()[0].id;
    let frame_weight = model.member_self_weight(member).unwrap();
    let wall_weight = RHO_CONCRETE * G * 0.2 * 4.0;
    let solid_weight = RHO_SOLID * G * 1.0;
    let expected = frame_weight + wall_weight + solid_weight;

    let r = reaction_sum(&direct);
    // Reactions are −(applied loads) for a supported structure.
    assert!(
        (r[1].abs() - expected).abs() <= 1e-9 * expected,
        "total weight: reactions {:.12e}, expected {:.12e}",
        r[1].abs(),
        expected
    );
    // The wall's normal is Z: a reused pressure would show up here.
    assert!(
        r[2].abs() <= 1e-9 * expected,
        "self weight must not act along the wall normal: R_z = {:.6e}",
        r[2]
    );
    assert!(r[0].abs() <= 1e-9 * expected);

    // Prepared path: same loads, one factorisation.
    let cases = viewport_poc::model_bridge::frame_load_cases(&model, &frame).unwrap();
    let (_, prepared_case) = cases
        .iter()
        .find(|(id, _)| *id == case)
        .expect("the case is mapped");
    assert_eq!(prepared_case.shell_body_loads.len(), 1);
    assert_eq!(prepared_case.solid_loads.len(), 1);

    let prepared = frame.prepare().unwrap();
    let cased = prepared.solve_case(prepared_case).unwrap().result;
    let rp = reaction_sum(&cased);
    for k in 0..3 {
        assert!(
            (r[k] - rp[k]).abs() <= 1e-10 * expected,
            "prepared/direct axis {k}: {:.12e} vs {:.12e}",
            rp[k],
            r[k]
        );
    }
}

#[test]
fn zero_density_elements_are_excluded_and_reported() {
    let mut m = EditModel::new();
    // Two identical walls: one concrete, one "massless placeholder".
    let heavy = m
        .add_material("Concrete", 30e9, 12.5e9, RHO_CONCRETE)
        .unwrap();
    let massless = m.add_material("Placeholder", 30e9, 12.5e9, 0.0).unwrap();

    for (x, material) in [(0.0, heavy), (5.0, massless)] {
        let s = [
            m.add_node(x, 0.0, 0.0).unwrap(),
            m.add_node(x + 2.0, 0.0, 0.0).unwrap(),
            m.add_node(x + 2.0, 2.0, 0.0).unwrap(),
            m.add_node(x, 2.0, 0.0).unwrap(),
        ];
        m.add_shell(s, Some(material), 0.2).unwrap();
        for n in s {
            m.set_support(n, SupportSpec::fixed()).unwrap();
        }
    }
    let case = m.load_cases()[0].id;
    m.set_case_self_weight(case, true).unwrap();

    let warnings = m.self_weight_warnings(case);
    assert_eq!(
        warnings.len(),
        1,
        "exactly the massless shell: {warnings:?}"
    );
    assert!(
        warnings[0].contains("SH1"),
        "names the shell: {}",
        warnings[0]
    );

    let frame = m.to_frame_model_for_case(case).unwrap();
    assert_eq!(
        frame.shell_body_loads().len(),
        1,
        "only the shell with density contributes"
    );
    let r = frame.solve().unwrap();
    let total = reaction_sum(&r)[1].abs();
    let expected = RHO_CONCRETE * G * 0.2 * 4.0;
    assert!(
        (total - expected).abs() <= 1e-10 * expected,
        "the massless shell must add no weight: got {total:.12e}, expected {expected:.12e}"
    );

    // And the warning reaches the Analysis panel's summary.
    let summary = viewport_poc::app_state::ModelSummary::from_model(&m);
    assert!(
        summary.warnings.iter().any(|w| w.contains("SH1")),
        "self-weight exclusion must be surfaced: {:?}",
        summary.warnings
    );
}
