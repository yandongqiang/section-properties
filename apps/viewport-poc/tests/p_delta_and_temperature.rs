//! Adapter integration tests for P-Delta analysis and member temperature loads.
//!
//! These tests exercise the full `Project → EditModel → FrameModel3D → solver`
//! path, verifying that the new features are correctly wired through the
//! adapter layer.

use structural_analysis::FrameAnalysisResult3D;
use viewport_poc::app_state::{AnalysisKind, Project};
use viewport_poc::edit_model::{
    EditModel, LoadCaseId, MemberId, MemberTemperatureLoad3D, NodalLoadSpec, SupportSpec,
};
use viewport_poc::section_def::SectionDef;

// ── Helpers ───────────────────────────────────────────────────────────

fn assign_rect_section(model: &mut EditModel, member: MemberId, designation: &str) {
    let definition = SectionDef::from_designation(designation)
        .unwrap_or_else(|| panic!("{designation:?} must be a designation"));
    let (_, geo) = definition
        .compute_geometry()
        .unwrap_or_else(|e| panic!("{designation:?}: {e}"));
    let id = model
        .add_section(designation, geo.area, geo.iy, geo.iz, 1.0e-5)
        .expect("valid section");
    model.assign_section(member, id).expect("member exists");
}

fn first_case_result(project: &Project) -> &FrameAnalysisResult3D {
    &project.analysis.as_ref().expect("analysis exists").cases[0].result
}

fn fully_fixed() -> SupportSpec {
    SupportSpec::custom([
        Some(0.0),
        Some(0.0),
        Some(0.0),
        Some(0.0),
        Some(0.0),
        Some(0.0),
    ])
}

// ── P-Delta ───────────────────────────────────────────────────────────

/// A cantilever column under axial compression plus a small lateral load
/// deflects more under P-Delta than under linear static, because the
/// geometric stiffness softens the structure.
#[test]
fn p_delta_amplifies_lateral_deflection() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 5.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [1.0, 0.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    model.set_active_case(LoadCaseId(0)).unwrap();
    let p_lateral = 1.0e3;
    let p_axial = -200.0e3;
    model
        .set_nodal_load(
            b,
            NodalLoadSpec::new(p_lateral, p_axial, 0.0, 0.0, 0.0, 0.0),
        )
        .unwrap();

    let mut project = Project::empty();
    project.load_model("Cantilever".into(), model);

    project.set_analysis_kind(AnalysisKind::Static);
    project.solve().expect("static solve");
    let static_dx = first_case_result(&project).displacements[6];

    project.set_analysis_kind(AnalysisKind::StaticWithPDelta);
    project.solve().expect("P-Delta solve");
    let pdelta_dx = first_case_result(&project).displacements[6];

    assert!(
        pdelta_dx.abs() > static_dx.abs(),
        "P-Delta lateral deflection ({pdelta_dx}) should exceed static ({static_dx})"
    );
    assert!(
        pdelta_dx * static_dx > 0.0,
        "P-Delta and static deflections should have the same sign"
    );
}

/// P-Delta with no compressive axial force should match linear static
/// (the geometric stiffness is zero when axial forces are zero or tensile).
#[test]
fn p_delta_without_compression_matches_static() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(5.0, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    model.set_active_case(LoadCaseId(0)).unwrap();
    model
        .set_nodal_load(b, NodalLoadSpec::new(0.0, -1.0e3, 0.0, 0.0, 0.0, 0.0))
        .unwrap();

    let mut project = Project::empty();
    project.load_model("Cantilever".into(), model);

    project.set_analysis_kind(AnalysisKind::Static);
    project.solve().expect("static solve");
    let static_dy = first_case_result(&project).displacements[7];

    project.set_analysis_kind(AnalysisKind::StaticWithPDelta);
    project.solve().expect("P-Delta solve");
    let pdelta_dy = first_case_result(&project).displacements[7];

    let rel = (pdelta_dy - static_dy).abs() / static_dy.abs();
    assert!(
        rel < 1.0e-10,
        "P-Delta ({pdelta_dy}) should match static ({static_dy}) with no compression, rel diff = {rel}"
    );
}

// ── Temperature loads ─────────────────────────────────────────────────

/// A fully fixed beam heated uniformly develops an axial compressive force
/// `N = E·A·α·ΔT` (the supports prevent expansion).  This tests the full
/// adapter path: `EditModel` temperature load → `model_bridge` conversion →
/// `FrameLoadCase3D` → solver.
#[test]
fn temperature_load_in_fixed_beam_produces_thermal_axial_force() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(3.0, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    model.set_support(b, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    let alpha = 1.2e-5;
    let material_id = model.materials()[0].id;
    model.set_material_alpha(material_id, alpha).unwrap();

    let delta_t = 100.0;
    model.set_active_case(LoadCaseId(0)).unwrap();
    model
        .set_member_temperature(member, MemberTemperatureLoad3D::new(delta_t, 0.0, 0.0))
        .unwrap();

    let mut project = Project::empty();
    project.load_model("Fixed beam".into(), model);
    project.set_analysis_kind(AnalysisKind::Static);
    project.solve().expect("solve must succeed");

    let result = first_case_result(&project);
    let ends = result.member_end_forces(0).expect("member 0 exists");

    let e = 200.0e9;
    let definition = SectionDef::from_designation("RECT 100×200").unwrap();
    let (_, geo) = definition.compute_geometry().unwrap();
    let expected_n = e * geo.area * alpha * delta_t;

    let axial_i = ends[0];
    let axial_j = ends[6];
    assert!(
        (axial_i - expected_n).abs() / expected_n < 1.0e-6,
        "node-i axial force {axial_i} should match E·A·α·ΔT = {expected_n}"
    );
    assert!(
        (axial_j + expected_n).abs() / expected_n < 1.0e-6,
        "node-j axial force {axial_j} should match -E·A·α·ΔT = {}",
        -expected_n
    );
}

/// Temperature loads with `alpha = 0` (the default) produce no forces,
/// so the displacements and reactions should be zero.
#[test]
fn temperature_load_with_zero_alpha_produces_no_force() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(3.0, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    model.set_support(b, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    model.set_active_case(LoadCaseId(0)).unwrap();
    model
        .set_member_temperature(member, MemberTemperatureLoad3D::new(100.0, 0.0, 0.0))
        .unwrap();

    let mut project = Project::empty();
    project.load_model("Fixed beam".into(), model);
    project.set_analysis_kind(AnalysisKind::Static);
    project.solve().expect("solve must succeed");

    let result = first_case_result(&project);
    let max_disp = result
        .displacements
        .iter()
        .copied()
        .fold(0.0f64, |acc, x| acc.max(x.abs()));
    assert!(
        max_disp < 1.0e-12,
        "displacements should be zero with alpha=0, max = {max_disp}"
    );
}

/// Temperature load set and cleared: the model returns to the unloaded state.
#[test]
fn temperature_load_clear_removes_the_load() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(3.0, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    model.set_support(b, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    let material_id = model.materials()[0].id;
    model.set_material_alpha(material_id, 1.2e-5).unwrap();

    model
        .set_member_temperature(member, MemberTemperatureLoad3D::new(50.0, 0.0, 0.0))
        .unwrap();
    assert!(model.has_member_temperature(member));

    model.clear_member_temperature(member).unwrap();
    assert!(!model.has_member_temperature(member));
    assert!(model.member_temperature(member).is_none());
}

/// A temperature gradient bends a cantilever: the tip deflects in the
/// direction of the hotter face.
#[test]
fn temperature_gradient_bends_cantilever() {
    let mut model = EditModel::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(3.0, 0.0, 0.0).unwrap();
    let member = model.add_member(a, b).unwrap();
    model.set_member_ref_vec(member, [0.0, 1.0, 0.0]).unwrap();
    model.set_support(a, fully_fixed()).unwrap();
    assign_rect_section(&mut model, member, "RECT 100×200");

    let alpha = 1.2e-5;
    let material_id = model.materials()[0].id;
    model.set_material_alpha(material_id, alpha).unwrap();

    let grad_y = 10.0;
    model.set_active_case(LoadCaseId(0)).unwrap();
    model
        .set_member_temperature(member, MemberTemperatureLoad3D::new(0.0, grad_y, 0.0))
        .unwrap();

    let mut project = Project::empty();
    project.load_model("Cantilever".into(), model);
    project.set_analysis_kind(AnalysisKind::Static);
    project.solve().expect("solve must succeed");

    let result = first_case_result(&project);
    let tip_dy = result.displacements[7];
    assert!(
        tip_dy.abs() > 1.0e-6,
        "temperature gradient should produce non-zero tip deflection, got {tip_dy}"
    );
}
