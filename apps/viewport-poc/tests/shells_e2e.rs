//! Phase 160: flat shells as a first-class model entity, end to end.
//!
//! Covers the app's data path without any GUI:
//!
//! 1. `shell_round_trips_through_v5` — save → load → identical shells,
//!    corner order, material, thickness, shear correction and pressure loads,
//!    with no bridge warnings;
//! 2. `plate_and_beam_solve_through_the_app_path` — four quads plus a frame
//!    member sharing a node solve through `Project::run_static_analysis`
//!    (`Project::solve`), the reactions balance the applied load, and the
//!    result is identical to the same model built directly as a
//!    `FrameModel3D`;
//! 3. `shell_without_material_is_refused_with_a_clear_error` — the analysis and
//!    the v5 write both refuse instead of guessing a material;
//! 4. `legacy_project_unaffected` — the v1 golden fixture still loads (zero
//!    shells), solves to the same tip deflection, and round-trips its result.

use std::path::PathBuf;

use viewport_poc::{
    app_state::Project,
    edit_model::{EditError, EditModel, ShellId, SupportSpec},
    persistence,
};

use structural_analysis::{
    FrameLoadCase3D, FrameModel3D, FrameSection3D, FrameShellLoad, ShellMaterial,
    element_pressure_load,
};
use viewport_poc::scene::quad_normal;

const E: f64 = 200e9;
const G: f64 = 80e9;
const RHO: f64 = 7850.0;
const AREA: f64 = 1e-3;
const IY: f64 = 2e-6;
const IZ: f64 = 1e-6;
const J: f64 = 3e-6;
const THICKNESS: f64 = 0.05;
const PRESSURE: f64 = -5_000.0;
const NODAL_FZ: f64 = -1_000.0;

/// Nine nodes on a 3 × 3 grid in the global XY plane (1 m spacing), four
/// quads, one member out of the corner, one material and one case.
///
/// Node index = `3·j + i`, so the centre node is index 4.  Quads are listed
/// counter-clockwise seen from `+Z`.
fn plate_model() -> (EditModel, structural_model::MaterialId) {
    let mut m = EditModel::new();
    let mut nodes = Vec::with_capacity(9);
    for j in 0..3 {
        for i in 0..3 {
            nodes.push(m.add_node(i as f64, j as f64, 0.0).unwrap());
        }
    }
    let material = m.add_material("Steel", E, G, RHO).unwrap();

    // Boundary nodes (everything but the centre) and the member's far end are
    // fixed, so the plate is statically stable and its reactions balance the
    // applied load exactly.
    for index in [0usize, 1, 2, 3, 5, 6, 7, 8] {
        m.set_support(nodes[index], SupportSpec::fixed()).unwrap();
    }
    let tip = m.add_node(-1.0, 0.0, 0.0).unwrap();
    m.set_support(tip, SupportSpec::fixed()).unwrap();

    // One frame member sharing the plate's corner node.
    m.add_member(nodes[0], tip).unwrap();

    for quad in [[0, 1, 4, 3], [1, 2, 5, 4], [3, 4, 7, 6], [4, 5, 8, 7]] {
        let shell = m
            .add_shell(
                [
                    nodes[quad[0]],
                    nodes[quad[1]],
                    nodes[quad[2]],
                    nodes[quad[3]],
                ],
                Some(material),
                THICKNESS,
            )
            .unwrap();
        m.set_shell_pressure(shell, PRESSURE).unwrap();
    }

    m.set_nodal_load(
        nodes[4],
        viewport_poc::edit_model::NodalLoadSpec::new(0.0, 0.0, NODAL_FZ, 0.0, 0.0, 0.0),
    )
    .unwrap();

    (m, material)
}

#[test]
fn shell_round_trips_through_v5() {
    let (model, material) = plate_model();
    assert_eq!(model.n_shells(), 4);
    assert_eq!(model.shell_pressures_all().len(), 4);

    let json = persistence::serialize_project(&model).expect("save to v5");
    let loaded = persistence::deserialize_project(&json).expect("load from v5");

    assert!(
        loaded.load_warnings().is_empty(),
        "a shell-only document must cross the bridge losslessly, got {:?}",
        loaded.load_warnings()
    );
    assert_eq!(loaded.n_shells(), 4, "every shell survives");
    assert_eq!(loaded.shell_pressures_all().len(), 4, "pressures survive");

    for (before, after) in model.shells().iter().zip(loaded.shells()) {
        assert_eq!(before.id, after.id, "shell ids are preserved");
        assert_eq!(before.nodes, after.nodes, "corner order is preserved");
        assert_eq!(after.material_id, Some(material));
        assert_eq!(before.thickness, after.thickness);
        assert_eq!(before.shear_correction, after.shear_correction);
        assert_eq!(before.shear_correction, 5.0 / 6.0);
    }
    for (before, after) in model
        .shell_pressures_all()
        .iter()
        .zip(loaded.shell_pressures_all())
    {
        assert_eq!(before, after, "pressure, shell and case cross exactly");
    }

    // Saving again is byte-stable (nothing drifts while crossing).
    let json_again = persistence::serialize_project(&loaded).expect("second save");
    assert_eq!(json, json_again);
}

#[test]
fn plate_and_beam_solve_through_the_app_path() {
    let (model, _material) = plate_model();

    let mut project = Project::empty();
    project.load_model("Plate".to_string(), model);
    project.solve().expect("the plate must solve");
    let app = project.analysis_result().expect("result is current");

    // ── Equilibrium: ΣR = −Σ(applied) ────────────────────────────────
    // The core returns `R = K·u − f`, i.e. the force the supports apply to
    // the structure, so the reaction sum is minus the applied load.
    let plate_area = 4.0; // four 1 m × 1 m quads
    let applied_fz = PRESSURE * plate_area + NODAL_FZ;
    let sum_rz: f64 = app.reactions.iter().skip(2).step_by(6).sum();
    let residual = (sum_rz + applied_fz).abs();
    assert!(
        residual <= 1e-9 * applied_fz.abs(),
        "ΣR_z = {sum_rz} should balance the applied {applied_fz} N (residual {residual:e})"
    );

    // ── Identical to a directly built FrameModel3D ───────────────────
    let direct = direct_frame_model();
    let mut case = FrameLoadCase3D::new("DL");
    // Centre node (index 4) carries the nodal load.
    for (dof, value) in [0.0, 0.0, NODAL_FZ, 0.0, 0.0, 0.0].into_iter().enumerate() {
        case.add_nodal_load(4, dof, value).unwrap();
    }
    for shell in 0..4 {
        case.add_shell_load(FrameShellLoad {
            shell,
            pressure: PRESSURE,
        })
        .unwrap();
    }
    let direct_case = direct
        .prepare()
        .expect("prepare the direct model")
        .solve_all(&[case], &[])
        .expect("solve the direct model");
    let direct_result = &direct_case.cases[0].result;

    assert_eq!(app.displacements.len(), direct_result.displacements.len());
    assert_eq!(app.reactions.len(), direct_result.reactions.len());

    let disp_scale = direct_result
        .displacements
        .iter()
        .fold(0.0_f64, |max, value| max.max(value.abs()))
        .max(1e-30);
    let react_scale = direct_result
        .reactions
        .iter()
        .fold(0.0_f64, |max, value| max.max(value.abs()))
        .max(1e-30);

    let mut max_disp_diff: f64 = 0.0;
    for (a, b) in app.displacements.iter().zip(&direct_result.displacements) {
        max_disp_diff = max_disp_diff.max((a - b).abs());
    }
    let mut max_react_diff: f64 = 0.0;
    for (a, b) in app.reactions.iter().zip(&direct_result.reactions) {
        max_react_diff = max_react_diff.max((a - b).abs());
    }
    assert!(
        max_disp_diff <= 1e-10 * disp_scale,
        "displacements differ by {max_disp_diff:e} (scale {disp_scale:e})"
    );
    assert!(
        max_react_diff <= 1e-10 * react_scale,
        "reactions differ by {max_react_diff:e} (scale {react_scale:e})"
    );
}

/// The same plate and member built directly in the analysis crate, in the same
/// insertion order as [`plate_model`].
fn direct_frame_model() -> FrameModel3D {
    let mut frame = FrameModel3D::new();
    for j in 0..3 {
        for i in 0..3 {
            frame.add_node(i as f64, j as f64, 0.0).unwrap();
        }
    }
    let section = FrameSection3D::new(E, G, AREA, IY, IZ, J).unwrap();
    // The app adds the member's far node after the nine plate nodes.
    frame.add_node(-1.0, 0.0, 0.0).unwrap();
    frame.add_member(0, 9, section, [0.0, 0.0, 1.0]).unwrap();

    // Poisson's ratio is derived from the app's (E, G) exactly as the app and
    // the v5 bridge derive it: E = 2G(1+ν).
    let nu = E / (2.0 * G) - 1.0;
    let material = ShellMaterial::new(E, nu).unwrap();
    let quads = [[0, 1, 4, 3], [1, 2, 5, 4], [3, 4, 7, 6], [4, 5, 8, 7]];
    for quad in quads {
        frame
            .add_shell_quad4_with_shear(quad, material, THICKNESS, 5.0 / 6.0)
            .unwrap();
    }

    for index in [0usize, 1, 2, 3, 5, 6, 7, 8, 9] {
        frame.fix_node(index).unwrap();
    }
    // The far node (index 9) was created after the nine plate nodes.
    assert_eq!(frame.n_nodes(), 10);
    frame
}

#[test]
fn shell_without_material_is_refused_with_a_clear_error() {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(1.0, 0.0, 0.0).unwrap();
    let c = m.add_node(1.0, 1.0, 0.0).unwrap();
    let d = m.add_node(0.0, 1.0, 0.0).unwrap();
    m.set_support(a, SupportSpec::fixed()).unwrap();
    let shell = m.add_shell([a, b, c, d], None, THICKNESS).unwrap();
    assert_eq!(shell, ShellId(0));

    let error = m
        .to_frame_model()
        .expect_err("no material to build E/ν from");
    assert_eq!(error, EditError::ShellMaterialMissing(shell));
    let message = error.message();
    assert!(
        message.contains("has no material") && message.contains("assign"),
        "the diagnostic must say what to do: {message}"
    );
    assert!(
        message.contains(&format!("SH{}", shell.0)),
        "the diagnostic must name the shell: {message}"
    );

    // The v5 write refuses too (the forward bridge reports the field).
    let save = persistence::serialize_project(&m).expect_err("cannot be written");
    let reported = format!("{save}");
    assert!(
        reported.contains("shell.material"),
        "the save error must name the unreportable field: {reported}"
    );

    // Assigning a material fixes both paths.
    let material = m.add_material("Steel", E, G, RHO).unwrap();
    m.set_shell_material(shell, Some(material)).unwrap();
    m.to_frame_model()
        .expect("a shell with a table entry builds");
    persistence::serialize_project(&m).expect("and saves");
}

/// The same four corners in both windings: the right-hand normal negates and
/// the consistent pressure load (and its resultant `Σf`) negates with it —
/// so a "flip winding" in the create dialog can never be a surprise for the
/// pressure direction.
#[test]
fn flip_winding_reverses_the_normal_and_the_pressure_direction() {
    let ccw: [[f64; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ];
    // Reversed order, exactly what the dialog's "flip winding" commits.
    let flipped: [[f64; 3]; 4] = [ccw[0], ccw[3], ccw[2], ccw[1]];

    // ── Normal ──
    let n_ccw = quad_normal(&ccw);
    let n_flipped = quad_normal(&flipped);
    assert_eq!(n_ccw, [0.0, 0.0, 1.0], "CCW seen from +z ⇒ normal +z");
    assert_eq!(
        n_flipped,
        [0.0, 0.0, -1.0],
        "the flipped winding negates it"
    );

    // ── Consistent load ──
    let pressure = 2_500.0;
    let f_ccw = element_pressure_load(&ccw, pressure).expect("ccw is a valid quad");
    let f_flipped = element_pressure_load(&flipped, pressure).expect("flipped is a valid quad");

    // Component-wise negation of the whole 24-DOF consistent load.
    for dof in 0..24 {
        assert_eq!(
            f_ccw[dof], -f_flipped[dof],
            "component {dof}: {} vs {}",
            f_ccw[dof], f_flipped[dof]
        );
    }

    // The resultant Σf is q·A·n along the element normal, so it negates too.
    let resultant = |f: &[f64; 24]| -> [f64; 3] {
        let mut sum = [0.0; 3];
        for node in 0..4 {
            for axis in 0..3 {
                sum[axis] += f[6 * node + axis];
            }
        }
        sum
    };
    let area = 2.0; // 2 m × 1 m
    let sum_ccw = resultant(&f_ccw);
    let sum_flipped = resultant(&f_flipped);
    for axis in 0..3 {
        assert!(
            (sum_ccw[axis] + sum_flipped[axis]).abs() <= 1e-9 * (pressure * area),
            "Σf axis {axis} must negate: {sum_ccw:?} vs {sum_flipped:?}"
        );
    }
    assert!(
        (sum_ccw[2] - pressure * area).abs() < 1e-9,
        "Σf_z = q·A·(+n)"
    );
    assert!(
        (sum_flipped[2] + pressure * area).abs() < 1e-9,
        "Σf_z = q·A·(−n)"
    );

    // And through the model layer: `add_shell` accepts both windings, and the
    // frame model keeps each shell's own node order (so its +normal — and the
    // direction of its pressure — follows the winding).
    let mut m = EditModel::new();
    let mut nodes = Vec::new();
    for corner in &ccw {
        nodes.push(m.add_node(corner[0], corner[1], corner[2]).unwrap());
    }
    let material = m.add_material("Steel", E, G, RHO).unwrap();
    m.add_shell(
        [nodes[0], nodes[1], nodes[2], nodes[3]],
        Some(material),
        THICKNESS,
    )
    .unwrap();
    m.add_shell(
        [nodes[0], nodes[3], nodes[2], nodes[1]],
        Some(material),
        THICKNESS,
    )
    .unwrap();
    let frame = m.to_frame_model().expect("both windings are valid shells");
    assert_eq!(frame.n_shells(), 2);
    assert_eq!(
        frame.shell(0).unwrap().nodes,
        [0, 1, 2, 3],
        "CCW order preserved"
    );
    assert_eq!(
        frame.shell(1).unwrap().nodes,
        [0, 3, 2, 1],
        "flipped order preserved"
    );
}

#[test]
fn legacy_project_unaffected() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("golden_v1.saproject");
    let model = persistence::load_project(&path).expect("golden fixture loads");

    assert_eq!(model.n_nodes(), 2);
    assert_eq!(model.n_members(), 1);
    assert_eq!(model.n_shells(), 0, "a legacy model has no shells");
    assert!(
        model.shell_pressures_all().is_empty(),
        "and no shell pressures"
    );
    assert!(
        model.load_warnings().is_empty(),
        "shells must not be reported as unrepresentable: {:?}",
        model.load_warnings()
    );

    let frame = model.to_frame_model().expect("legacy model builds");
    assert_eq!(frame.n_shells(), 0);
    let result = frame.solve().expect("legacy model solves");
    let tip_vy = result.displacements[7];
    // The golden fixture's section has I = 2e-6 m⁴ (see
    // persistence_integration::golden_v1_solves_...).
    let expected = -1000.0 * 3.0_f64.powi(3) / (3.0 * E * 2e-6);
    let rel_err = ((tip_vy - expected) / expected).abs();
    assert!(
        rel_err < 1e-4,
        "tip displacement {tip_vy} should still match the cantilever formula \
         {expected} (rel_err={rel_err})"
    );

    // Save → load keeps the model free of shells and solves identically.
    let json = persistence::serialize_project(&model).expect("save the legacy model as v5");
    let reloaded = persistence::deserialize_project(&json).expect("load it back");
    assert_eq!(reloaded.n_shells(), 0);
    assert!(
        reloaded.load_warnings().is_empty(),
        "{:?}",
        reloaded.load_warnings()
    );
    let reloaded_result = reloaded.to_frame_model().unwrap().solve().unwrap();
    assert_eq!(
        reloaded_result.displacements, result.displacements,
        "the round trip must not change a single displacement"
    );
}
