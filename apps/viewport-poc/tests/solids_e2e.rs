//! B4c: solid elements as a first-class model entity, end to end.
//!
//! Covers the app's data path without any GUI, mirroring `shells_e2e.rs`:
//!
//! 1. `solid_round_trips_through_v5` — save → load → identical solids of both
//!    kinds, node order, material and body loads, with no bridge warnings;
//! 2. `solid_block_solves_through_the_app_path` — a Tet4 and a Hex8 block
//!    solve through `Project::solve`, the reactions balance the applied body
//!    loads (forces **and** moments), and the result is identical to the same
//!    model built directly as a `FrameModel3D`;
//! 3. `solid_without_material_is_refused_with_a_clear_error` — the analysis and
//!    the v5 write both refuse instead of guessing a material;
//! 4. `legacy_project_unaffected` — the v1 golden fixture still loads (zero
//!    solids), solves to the same tip deflection, and round-trips.

use std::path::PathBuf;

use viewport_poc::{
    app_state::Project,
    edit_model::{EditError, EditModel, SolidId, SupportSpec},
    persistence,
};

use structural_analysis::{FrameLoadCase3D, FrameModel3D, FrameSolidLoad, SolidMaterial};

const E: f64 = 200e9;
const G: f64 = 80e9;
const RHO: f64 = 7850.0;

/// Total body force on the Tet4 block (N).
const TET4_TOTAL: f64 = 6_000.0;
/// Total body force on the Hex8 block (N).
const HEX8_TOTAL: f64 = 12_000.0;

/// The app stores a body load as a **total force** along a unit direction; the
/// analysis consumes force per unit volume.  The unit Tet4 has V = 1/6 m³ and
/// the unit Hex8 V = 1 m³.
const TET4_VOLUME: f64 = 1.0 / 6.0;
const HEX8_VOLUME: f64 = 1.0;

/// One Tet4 at the origin, one unit Hex8 block offset by +2 m in x, a steel
/// material, and a −Z body load on each.  The two elements share no nodes.
///
/// Node order is the schema's: Tet4 `(0,0,0) (1,0,0) (0,1,0) (0,0,1)`, Hex8
/// bottom face CCW from +Z then the top face in the same order.
fn solid_model() -> (EditModel, structural_model::MaterialId, SolidId, SolidId) {
    let mut m = EditModel::new();
    let material = m.add_material("Steel", E, G, RHO).unwrap();

    let t0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let t1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let t2 = m.add_node(0.0, 1.0, 0.0).unwrap();
    let t3 = m.add_node(0.0, 0.0, 1.0).unwrap();
    let tet = m.add_solid_tet4([t0, t1, t2, t3], Some(material)).unwrap();

    let h0 = m.add_node(2.0, 0.0, 0.0).unwrap();
    let h1 = m.add_node(3.0, 0.0, 0.0).unwrap();
    let h2 = m.add_node(3.0, 1.0, 0.0).unwrap();
    let h3 = m.add_node(2.0, 1.0, 0.0).unwrap();
    let h4 = m.add_node(2.0, 0.0, 1.0).unwrap();
    let h5 = m.add_node(3.0, 0.0, 1.0).unwrap();
    let h6 = m.add_node(3.0, 1.0, 1.0).unwrap();
    let h7 = m.add_node(2.0, 1.0, 1.0).unwrap();
    let hex = m
        .add_solid_hex8([h0, h1, h2, h3, h4, h5, h6, h7], Some(material))
        .unwrap();

    m.set_solid_load(tet, [0.0, 0.0, -1.0], TET4_TOTAL).unwrap();
    m.set_solid_load(hex, [0.0, 0.0, -1.0], HEX8_TOTAL).unwrap();

    (m, material, tet, hex)
}

#[test]
fn solid_round_trips_through_v5() {
    let (model, material, tet, hex) = solid_model();
    assert_eq!(model.n_solids(), 2);
    assert_eq!(model.n_solid_loads(), 2);

    let json = persistence::serialize_project(&model).expect("save to v5");
    let loaded = persistence::deserialize_project(&json).expect("load from v5");

    assert!(
        loaded.load_warnings().is_empty(),
        "a solid-only document must cross the bridge losslessly, got {:?}",
        loaded.load_warnings()
    );
    assert_eq!(loaded.n_solids(), 2, "both solids survive");
    assert_eq!(loaded.n_solid_loads(), 2, "both body loads survive");

    let tet_before = &model.solid_tet4s()[0];
    let tet_after = &loaded.solid_tet4s()[0];
    assert_eq!(tet_before.id, tet, "the Tet4 id is preserved");
    assert_eq!(tet_after.id, tet_before.id);
    assert_eq!(tet_after.nodes, tet_before.nodes, "node order is preserved");
    assert_eq!(tet_after.material_id, Some(material));

    let hex_before = &model.solid_hex8s()[0];
    let hex_after = &loaded.solid_hex8s()[0];
    assert_eq!(hex_before.id, hex, "the Hex8 id is preserved");
    assert_eq!(hex_after.id, hex_before.id);
    assert_eq!(hex_after.nodes, hex_before.nodes, "node order is preserved");
    assert_eq!(hex_after.material_id, Some(material));

    assert_eq!(
        loaded.solid_loads_all(),
        model.solid_loads_all(),
        "direction, total force, solid and case cross exactly"
    );
    assert_eq!(loaded.next_solid_id(), model.next_solid_id());

    // Saving again is byte-stable (nothing drifts while crossing).
    let json_again = persistence::serialize_project(&loaded).expect("second save");
    assert_eq!(json, json_again);
}

/// Global coordinates of a node id, read through the public `EditModel` API.
fn node_xyz(model: &EditModel, id: viewport_poc::edit_model::NodeId) -> [f64; 3] {
    let node = model.node(id).expect("node exists");
    [node.x, node.y, node.z]
}

#[test]
fn solid_block_solves_through_the_app_path() {
    let (mut model, _material, tet, hex) = solid_model();

    // A Tet4 with three corners fixed is stable; the Hex8 block is cantilevered
    // off its bottom face.  Reactions therefore balance the body loads exactly.
    for node in [
        viewport_poc::edit_model::NodeId(0),
        viewport_poc::edit_model::NodeId(1),
        viewport_poc::edit_model::NodeId(2),
        viewport_poc::edit_model::NodeId(4),
        viewport_poc::edit_model::NodeId(5),
        viewport_poc::edit_model::NodeId(6),
        viewport_poc::edit_model::NodeId(7),
    ] {
        model.set_support(node, SupportSpec::fixed()).unwrap();
    }

    let mut project = Project::empty();
    project.load_model("Solid blocks".to_string(), model.clone());
    project.solve().expect("the solid blocks must solve");
    let app = project.analysis_result().expect("result is current");

    // ── The unit conversion the app promises ─────────────────────────
    let frame = model.to_frame_model().expect("app model builds");
    assert_eq!(frame.n_solids(), 2);
    let magnitude_of = |element: usize| {
        frame
            .solid_loads()
            .iter()
            .find(|load| load.element == element)
            .expect("each solid carries its body load")
            .magnitude
    };
    assert!((magnitude_of(0) - TET4_TOTAL / TET4_VOLUME).abs() < 1e-9);
    assert!((magnitude_of(1) - HEX8_TOTAL / HEX8_VOLUME).abs() < 1e-9);

    // ── Equilibrium: ΣR = −Σ(applied), forces and moments ────────────
    // The core returns `R = K·u − f`, i.e. the force the supports apply to
    // the structure, so the reaction sum is minus the applied load.  A uniform
    // body load is statically equivalent to its resultant at the element
    // centroid, so the applied moment is `r_c × F`.
    let centroid = |ids: &[viewport_poc::edit_model::NodeId]| {
        let mut sum = [0.0; 3];
        for id in ids {
            let p = node_xyz(&model, *id);
            for axis in 0..3 {
                sum[axis] += p[axis];
            }
        }
        [
            sum[0] / ids.len() as f64,
            sum[1] / ids.len() as f64,
            sum[2] / ids.len() as f64,
        ]
    };
    let tet_centroid = centroid(&model.solid_nodes(tet).unwrap());
    let hex_centroid = centroid(&model.solid_nodes(hex).unwrap());

    let mut applied_force = [0.0; 3];
    let mut applied_moment = [0.0; 3];
    for (centre, total) in [(tet_centroid, TET4_TOTAL), (hex_centroid, HEX8_TOTAL)] {
        let force = [0.0, 0.0, -total];
        for axis in 0..3 {
            applied_force[axis] += force[axis];
        }
        applied_moment[0] += centre[1] * force[2] - centre[2] * force[1];
        applied_moment[1] += centre[2] * force[0] - centre[0] * force[2];
        applied_moment[2] += centre[0] * force[1] - centre[1] * force[0];
    }

    let mut sum_r = [0.0; 3];
    let mut sum_m = [0.0; 3];
    for (index, reaction) in app.reactions.chunks_exact(6).enumerate() {
        let id = viewport_poc::edit_model::NodeId(index as u32);
        let p = node_xyz(&model, id);
        let force = [reaction[0], reaction[1], reaction[2]];
        for axis in 0..3 {
            sum_r[axis] += force[axis];
        }
        // Reaction couples plus the moment of the reaction force about O.
        sum_m[0] += p[1] * force[2] - p[2] * force[1] + reaction[3];
        sum_m[1] += p[2] * force[0] - p[0] * force[2] + reaction[4];
        sum_m[2] += p[0] * force[1] - p[1] * force[0] + reaction[5];
    }

    let force_scale = applied_force
        .iter()
        .fold(0.0_f64, |max, value| max.max(value.abs()))
        .max(1.0);
    let moment_scale = applied_moment
        .iter()
        .fold(0.0_f64, |max, value| max.max(value.abs()))
        .max(1.0);
    let force_residual = (0..3)
        .map(|axis| (sum_r[axis] + applied_force[axis]).abs())
        .fold(0.0_f64, f64::max);
    let moment_residual = (0..3)
        .map(|axis| (sum_m[axis] + applied_moment[axis]).abs())
        .fold(0.0_f64, f64::max);
    println!(
        "ΣR = {sum_r:?} N, applied = {applied_force:?} N, force residual = {force_residual:e}"
    );
    println!(
        "ΣM = {sum_m:?} N·m, applied = {applied_moment:?} N·m, moment residual = {moment_residual:e}"
    );
    assert!(
        force_residual <= 1e-9 * force_scale,
        "ΣR = {sum_r:?} should balance the applied {applied_force:?} N (residual {force_residual:e})"
    );
    assert!(
        moment_residual <= 1e-9 * moment_scale,
        "ΣM = {sum_m:?} should balance the applied {applied_moment:?} N·m (residual {moment_residual:e})"
    );

    // ── Identical to a directly built FrameModel3D ───────────────────
    // Poisson's ratio is derived exactly as the app and the v5 bridge do it:
    // E = 2G(1+ν).
    let material = SolidMaterial::new(E, E / (2.0 * G) - 1.0).unwrap();
    let mut builder = FrameModel3D::new();
    for node in 0..12 {
        let p = node_xyz(&model, viewport_poc::edit_model::NodeId(node));
        builder.add_node(p[0], p[1], p[2]).unwrap();
    }
    let tet_idx = builder
        .add_solid_tet4([0, 1, 2, 3], material)
        .expect("direct Tet4");
    let hex_idx = builder
        .add_solid_hex8([4, 5, 6, 7, 8, 9, 10, 11], material)
        .expect("direct Hex8");
    for node in [0usize, 1, 2, 4, 5, 6, 7] {
        // Solid-only nodes carry translations only, so "fixed" is a pin — the
        // same mapping `EditModel::to_frame_model_for_case` applies.
        builder.pin_node(node).unwrap();
    }
    let mut case = FrameLoadCase3D::new("DL");
    case.add_solid_load(FrameSolidLoad {
        element: tet_idx,
        direction: [0.0, 0.0, -1.0],
        magnitude: TET4_TOTAL / TET4_VOLUME,
    })
    .unwrap();
    case.add_solid_load(FrameSolidLoad {
        element: hex_idx,
        direction: [0.0, 0.0, -1.0],
        magnitude: HEX8_TOTAL / HEX8_VOLUME,
    })
    .unwrap();
    let solved = builder
        .prepare()
        .expect("prepare the direct model")
        .solve_all(&[case], &[])
        .expect("solve the direct model");
    let direct_result = &solved.cases[0].result;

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
    println!(
        "app vs direct: max |Δu| = {max_disp_diff:e} (scale {disp_scale:e}), \
         max |ΔR| = {max_react_diff:e} (scale {react_scale:e})"
    );
    assert!(
        max_disp_diff <= 1e-10 * disp_scale,
        "displacements differ by {max_disp_diff:e} (scale {disp_scale:e})"
    );
    assert!(
        max_react_diff <= 1e-10 * react_scale,
        "reactions differ by {max_react_diff:e} (scale {react_scale:e})"
    );
}

#[test]
fn solid_without_material_is_refused_with_a_clear_error() {
    let mut m = EditModel::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
    let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.set_support(n0, SupportSpec::fixed()).unwrap();
    let solid = m.add_solid_tet4([n0, n1, n2, n3], None).unwrap();
    assert_eq!(solid, SolidId(0));

    let error = m
        .to_frame_model()
        .expect_err("no material to build E/ν from");
    assert_eq!(error, EditError::SolidMaterialMissing(solid));
    let message = error.message();
    assert!(
        message.contains("has no material") && message.contains("assign"),
        "the diagnostic must say what to do: {message}"
    );
    assert!(
        message.contains(&format!("So{}", solid.0)),
        "the diagnostic must name the solid: {message}"
    );

    // The v5 write refuses too (the forward bridge reports the field).
    let save = persistence::serialize_project(&m).expect_err("cannot be written");
    let reported = format!("{save}");
    assert!(
        reported.contains("solid.material"),
        "the save error must name the unreportable field: {reported}"
    );

    // Assigning a material fixes both paths.
    let material = m.add_material("Steel", E, G, RHO).unwrap();
    m.set_solid_material(solid, Some(material)).unwrap();
    m.to_frame_model()
        .expect("a solid with a table entry builds");
    persistence::serialize_project(&m).expect("and saves");
}

#[test]
fn legacy_project_unaffected() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("golden_v1.saproject");
    let model = persistence::load_project(&path).expect("golden fixture loads");

    assert_eq!(model.n_nodes(), 2);
    assert_eq!(model.n_members(), 1);
    assert_eq!(model.n_solids(), 0, "a legacy model has no solids");
    assert!(
        model.solid_loads_all().is_empty(),
        "and no solid body loads"
    );
    assert!(
        model.load_warnings().is_empty(),
        "solids must not be reported as unrepresentable: {:?}",
        model.load_warnings()
    );

    let frame = model.to_frame_model().expect("legacy model builds");
    assert_eq!(frame.n_solids(), 0);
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

    // Save → load keeps the model free of solids and solves identically.
    let json = persistence::serialize_project(&model).expect("save the legacy model as v5");
    let reloaded = persistence::deserialize_project(&json).expect("load it back");
    assert_eq!(reloaded.n_solids(), 0);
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
