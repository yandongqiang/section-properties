//! Regular-grid mesh generation (`EditModel::add_shell_mesh` /
//! `add_hex_mesh`).
//!
//! The stage exists for two reasons: 25 clicks to build a 5×5 plate by hand,
//! and — far more important — **node welding**.  A mesh generated next to
//! another must share the seam *nodes*, not two nodes at the same coordinates.
//! Test 3 is the decisive one: the welded pair carries load across the seam,
//! the geometrically identical unwelded pair does not.

use std::collections::HashSet;

use structural_model::MaterialId;

use viewport_poc::{
    app_state::Project,
    edit_history::EditHistory,
    edit_model::{
        EditError, EditModel, MESH_MAX_NODES, MeshAxes, MeshBox, NodalLoadSpec, NodeId, SupportSpec,
    },
    scene::quad_normal,
};

const E: f64 = 200e9;
const G: f64 = 80e9;
const RHO: f64 = 7850.0;
const THICKNESS: f64 = 0.05;

fn steel(model: &mut EditModel) -> MaterialId {
    model.add_material("Steel", E, G, RHO).unwrap()
}

fn coords(model: &EditModel, id: NodeId) -> [f64; 3] {
    let node = model.node(id).expect("node exists");
    [node.x, node.y, node.z]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn length(a: [f64; 3]) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn normalise(a: [f64; 3]) -> [f64; 3] {
    let len = length(a);
    [a[0] / len, a[1] / len, a[2] / len]
}

/// Quad area from the diagonal cross product (the same measure
/// `structural_model::validate_quad_geometry` and the analysis local frame
/// use).
fn quad_area(corners: &[[f64; 3]; 4]) -> f64 {
    0.5 * length(cross(
        sub(corners[2], corners[0]),
        sub(corners[3], corners[1]),
    ))
}

// ── 1. Counts ──────────────────────────────────────────────────────────

#[test]
fn shell_mesh_counts() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let report = model
        .add_shell_mesh(
            MeshAxes {
                origin: [0.0, 0.0, 0.0],
                u: [4.0, 0.0, 0.0],
                v: [0.0, 3.0, 0.0],
            },
            4,
            3,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap();

    assert_eq!(report.nodes_created, 20, "(4+1) × (3+1) grid nodes");
    assert_eq!(
        report.nodes_reused, 0,
        "an empty model has nothing to weld to"
    );
    assert_eq!(report.elements_created, 12, "4 × 3 quads");
    assert_eq!(model.nodes().len(), 20);
    assert_eq!(model.n_shells(), 12);
    assert_eq!(model.shells()[0].thickness, THICKNESS);
    assert_eq!(model.shells()[0].material_id, Some(material));
    assert_eq!(model.shells()[0].shear_correction, 5.0 / 6.0);
}

// ── 2. Welding ─────────────────────────────────────────────────────────

#[test]
fn shell_mesh_welds_adjacent_edges() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let a = MeshAxes {
        origin: [0.0, 0.0, 0.0],
        u: [2.0, 0.0, 0.0],
        v: [0.0, 2.0, 0.0],
    };
    let b = MeshAxes {
        origin: [2.0, 0.0, 0.0],
        u: [2.0, 0.0, 0.0],
        v: [0.0, 2.0, 0.0],
    };

    let first = model
        .add_shell_mesh(a, 2, 2, Some(material), THICKNESS, 5.0 / 6.0)
        .unwrap();
    let second = model
        .add_shell_mesh(b, 2, 2, Some(material), THICKNESS, 5.0 / 6.0)
        .unwrap();

    assert_eq!(first.nodes_created, 9);
    assert_eq!(first.nodes_reused, 0);
    assert_eq!(
        second.nodes_created, 6,
        "only the three non-seam nodes are new"
    );
    assert_eq!(second.nodes_reused, 3, "the shared edge is the seam");
    assert_eq!(model.nodes().len(), 15, "9 + 9 − 3 welded = 15, not 18");

    // Shells 0..4 are the first panel, 4..8 the second (insertion order).
    let first_shells = &model.shells()[..4];
    let second_shells = &model.shells()[4..];
    let first_nodes: HashSet<NodeId> = first_shells.iter().flat_map(|s| s.nodes).collect();
    let second_nodes: HashSet<NodeId> = second_shells.iter().flat_map(|s| s.nodes).collect();
    let seam: HashSet<NodeId> = first_nodes.intersection(&second_nodes).copied().collect();

    assert_eq!(seam.len(), 3, "the seam is one column of three nodes");
    for id in &seam {
        let position = coords(&model, *id);
        assert!(
            (position[0] - 2.0).abs() < 1e-12,
            "seam node {id:?} sits at x = {}, not 2",
            position[0]
        );
        assert!(
            first_nodes.contains(id) && second_nodes.contains(id),
            "seam node {id:?} must be referenced by elements from both meshes"
        );
    }
}

// ── 3. The decisive test: welded ≠ unwelded ────────────────────────────

/// Two 1 m × 1 m strips (2 × 1 quads each) in the XY plane:
///
/// * panel A spans x ∈ [0, 1], fixed along x = 0;
/// * panel B spans x ∈ [1, 2], fixed along x = 2;
/// * the seam at x = 1 carries a total downward load of 2 kN (1 kN per node).
///
/// Welded, the seam nodes are shared — including their **rotations** — so the
/// pair acts as one continuous 2 m span fixed at both ends, loaded at
/// midspan; the seam deflection is roughly a tenth of the isolated
/// cantilever's (fixed-fixed `PL³/192EI` with `L = 2` vs cantilever
/// `PL³/3EI` with `L = 1`).  Unwelded, panel A carries everything and panel B
/// does nothing.
fn two_cantilevers(welded: bool) -> EditModel {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let a = MeshAxes {
        origin: [0.0, 0.0, 0.0],
        u: [1.0, 0.0, 0.0],
        v: [0.0, 1.0, 0.0],
    };
    let b = MeshAxes {
        origin: [1.0, 0.0, 0.0],
        u: [1.0, 0.0, 0.0],
        v: [0.0, 1.0, 0.0],
    };

    let first = model
        .add_shell_mesh(a, 2, 1, Some(material), THICKNESS, 5.0 / 6.0)
        .unwrap();
    assert_eq!(first.nodes_created, 6);

    // Panel A's loaded (seam) column, captured before panel B exists so the
    // unwelded control does not load B's duplicate nodes.
    let seam_a: Vec<NodeId> = model
        .nodes()
        .iter()
        .filter(|n| (n.x - 1.0).abs() < 1e-12)
        .map(|n| n.id)
        .collect();
    assert_eq!(seam_a.len(), 2);

    if welded {
        let second = model
            .add_shell_mesh(b, 2, 1, Some(material), THICKNESS, 5.0 / 6.0)
            .unwrap();
        assert_eq!(second.nodes_reused, 2, "both seam nodes are shared");
    } else {
        // Same geometry, but panel B's nodes are separate ids: exactly what a
        // user gets by building the second plate by hand.  (Test 9 shows a
        // mesh and a hand-built plate are otherwise identical.)
        let mut grid = Vec::new();
        for i in 0..=2 {
            for j in 0..=1 {
                grid.push(
                    model
                        .add_node(1.0 + (i as f64) / 2.0, j as f64, 0.0)
                        .unwrap(),
                );
            }
        }
        for i in 0..2 {
            let quad = [
                grid[i * 2],
                grid[(i + 1) * 2],
                grid[(i + 1) * 2 + 1],
                grid[i * 2 + 1],
            ];
            model.add_shell(quad, Some(material), THICKNESS).unwrap();
        }
    }

    // Fixed edges: x = 0 (panel A) and x = 2 (panel B).
    let positions: Vec<(NodeId, [f64; 3])> = model
        .nodes()
        .iter()
        .map(|n| (n.id, [n.x, n.y, n.z]))
        .collect();
    let mut fixed_a = Vec::new();
    let mut fixed_b = Vec::new();
    for (id, p) in positions {
        if (p[0] - 0.0).abs() < 1e-12 {
            model.set_support(id, SupportSpec::fixed()).unwrap();
            fixed_a.push(id);
        } else if (p[0] - 2.0).abs() < 1e-12 {
            model.set_support(id, SupportSpec::fixed()).unwrap();
            fixed_b.push(id);
        }
    }
    assert_eq!(fixed_a.len(), 2);
    assert_eq!(fixed_b.len(), 2);
    for &node in &seam_a {
        model
            .set_nodal_load(node, NodalLoadSpec::new(0.0, 0.0, -1_000.0, 0.0, 0.0, 0.0))
            .unwrap();
    }
    model
}

fn solve(model: EditModel) -> (Vec<f64>, Vec<f64>) {
    let mut project = Project::empty();
    project.load_model("Mesh".to_string(), model);
    project.solve().expect("the model must solve");
    let result = project.analysis_result().expect("current result");
    (result.displacements.clone(), result.reactions.clone())
}

/// Largest |w| over the mesh's nodes at x = 1.
fn seam_deflection(model: &EditModel, result: &(Vec<f64>, Vec<f64>)) -> f64 {
    model
        .nodes()
        .iter()
        .filter(|n| (n.x - 1.0).abs() < 1e-12)
        .map(|n| {
            let index = model.node_index(n.id).unwrap();
            result.0[index * 6 + 2].abs()
        })
        .fold(0.0_f64, f64::max)
}

fn reactions_at_x(model: &EditModel, result: &(Vec<f64>, Vec<f64>), x: f64) -> f64 {
    model
        .nodes()
        .iter()
        .filter(|n| (n.x - x).abs() < 1e-12)
        .map(|n| result.1[model.node_index(n.id).unwrap() * 6 + 2])
        .sum()
}

#[test]
fn welded_mesh_is_structurally_connected() {
    let welded_model = two_cantilevers(true);
    let unwelded_model = two_cantilevers(false);

    assert_eq!(welded_model.nodes().len(), 10, "12 grid nodes − 2 welded");
    assert_eq!(unwelded_model.nodes().len(), 12, "two separate plates");
    assert_eq!(welded_model.n_shells(), 4);
    assert_eq!(unwelded_model.n_shells(), 4);

    let welded = solve(welded_model.clone());
    let unwelded = solve(unwelded_model.clone());

    // ── Equilibrium: ΣR_z = −Σ(applied) = +2 kN in both models ───────
    let sum_welded: f64 = welded.1.iter().skip(2).step_by(6).sum();
    let sum_unwelded: f64 = unwelded.1.iter().skip(2).step_by(6).sum();
    assert!(
        (sum_welded - 2_000.0).abs() <= 1e-9 * 2_000.0,
        "welded ΣR_z = {sum_welded} N should balance the 2 kN load"
    );
    assert!(
        (sum_unwelded - 2_000.0).abs() <= 1e-9 * 2_000.0,
        "unwelded ΣR_z = {sum_unwelded} N should balance the 2 kN load"
    );

    // ── The seam displacement: continuous span vs cantilever ──────────
    let d_welded = seam_deflection(&welded_model, &welded);
    let d_unwelded = seam_deflection(&unwelded_model, &unwelded);
    println!(
        "seam |w|: welded = {d_welded:.9e} m, unwelded = {d_unwelded:.9e} m, ratio = {:.6}",
        d_welded / d_unwelded
    );
    assert!(d_welded > 0.0 && d_unwelded > 0.0);
    assert!(
        d_welded < 0.75 * d_unwelded,
        "the welded seam must be propped by the second panel: \
         welded {d_welded:e} m vs unwelded {d_unwelded:e} m"
    );
    assert!(
        d_welded > 0.02 * d_unwelded,
        "the welded seam must still deflect (not a rigid support): \
         welded {d_welded:e} m vs unwelded {d_unwelded:e} m"
    );

    // ── Where the load goes ───────────────────────────────────────────
    let welded_a = reactions_at_x(&welded_model, &welded, 0.0);
    let welded_b = reactions_at_x(&welded_model, &welded, 2.0);
    let unwelded_a = reactions_at_x(&unwelded_model, &unwelded, 0.0);
    let unwelded_b = reactions_at_x(&unwelded_model, &unwelded, 2.0);
    println!(
        "reactions: welded A = {welded_a:.3} N, B = {welded_b:.3} N; \
         unwelded A = {unwelded_a:.3} N, B = {unwelded_b:.3} N"
    );
    assert!(
        welded_a > 0.3 * 2_000.0 && welded_b > 0.3 * 2_000.0,
        "a welded seam shares the load between both fixed edges \
         (A {welded_a} N, B {welded_b} N)"
    );
    assert!(
        unwelded_a > 0.999 * 2_000.0 && unwelded_b.abs() < 1e-9,
        "an unwelded seam leaves panel B idle \
         (A {unwelded_a} N, B {unwelded_b} N)"
    );

    // The welded seam is genuinely stiffer, not merely a different load split.
    assert!(
        d_unwelded / d_welded > 1.5,
        "welding must more than halve the tip deflection: \
         ratio {:.6}",
        d_unwelded / d_welded
    );
}

// ── 4. Winding, normals and area ───────────────────────────────────────

#[test]
fn shell_mesh_area_and_normals() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let u = [3.0, 0.0, 0.0];
    let v = [0.0, 2.0, 0.0];
    model
        .add_shell_mesh(
            MeshAxes {
                origin: [0.0, 0.0, 0.0],
                u,
                v,
            },
            3,
            2,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap();

    let expected_normal = normalise(cross(u, v));
    let mut total_area = 0.0;
    for shell in model.shells() {
        let corners = [
            coords(&model, shell.nodes[0]),
            coords(&model, shell.nodes[1]),
            coords(&model, shell.nodes[2]),
            coords(&model, shell.nodes[3]),
        ];
        total_area += quad_area(&corners);
        let normal = quad_normal(&corners);
        for axis in 0..3 {
            assert!(
                (normal[axis] - expected_normal[axis]).abs() <= 1e-12,
                "quad normal {normal:?} must equal normalize(u × v) {expected_normal:?}"
            );
        }
    }
    let expected_area = length(cross(u, v));
    assert!(
        (total_area - expected_area).abs() <= 1e-12,
        "Σ area {total_area} must equal |u × v| = {expected_area}"
    );
}

// ── 5. One undo step ───────────────────────────────────────────────────

#[test]
fn shell_mesh_is_one_undo_step() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let mut history = EditHistory::new(8);

    // A prior edit, so the second undo has something to restore.
    let empty = model.clone();
    let prior = model.add_node(9.0, 9.0, 9.0).unwrap();
    history.record_labeled(empty, "Add node");

    let before_mesh = model.clone();
    let revision_before = model.revision();
    let report = model
        .add_shell_mesh(
            MeshAxes {
                origin: [0.0, 0.0, 0.0],
                u: [2.0, 0.0, 0.0],
                v: [0.0, 2.0, 0.0],
            },
            2,
            2,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap();
    assert_eq!(report.elements_created, 4);
    assert_eq!(
        model.revision(),
        revision_before + 1,
        "the whole mesh is one revision bump"
    );
    assert_eq!(model.nodes().len(), 1 + 9);
    assert_eq!(model.n_shells(), 4);

    history.record_labeled(before_mesh, "Mesh 2 × 2");

    // One undo removes every node and shell the mesh created.
    let restored = history.undo(model).expect("one undo");
    assert_eq!(restored.n_shells(), 0, "no shell survives the undo");
    assert_eq!(restored.nodes().len(), 1, "only the prior node remains");
    assert_eq!(restored.nodes()[0].id, prior);

    // A second undo restores the state from before the prior edit.
    let restored_again = history.undo(restored).expect("second undo");
    assert_eq!(restored_again.nodes().len(), 0);
    assert_eq!(restored_again.n_shells(), 0);
    assert_eq!(restored_again.next_shell_id(), 0);
}

// ── 6. Hex counts, volume and winding ──────────────────────────────────

#[test]
fn hex_mesh_counts_and_volume() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let block = MeshBox {
        origin: [0.0, 0.0, 0.0],
        u: [2.0, 0.0, 0.0],
        v: [0.0, 2.0, 0.0],
        w: [0.0, 0.0, 2.0],
    };
    let report = model.add_hex_mesh(block, 2, 2, 2, Some(material)).unwrap();

    assert_eq!(report.nodes_created, 27, "3 × 3 × 3 grid nodes");
    assert_eq!(report.nodes_reused, 0);
    assert_eq!(report.elements_created, 8, "2 × 2 × 2 hexahedra");
    assert_eq!(model.nodes().len(), 27);
    assert_eq!(model.n_solids(), 8);

    let expected = dot(block.u, cross(block.v, block.w)).abs();
    let mut total_volume = 0.0;
    for solid in model.solid_hex8s() {
        let volume = model.solid_volume(solid.id).unwrap();
        assert!(
            volume > 0.0,
            "hex {} must have positive volume, got {volume:e}",
            solid.id.0
        );
        total_volume += volume;
    }
    assert!(
        (total_volume - expected).abs() <= 1e-12,
        "Σ volume {total_volume} must equal |u·(v × w)| = {expected}"
    );
}

// ── 7. Hex welding ─────────────────────────────────────────────────────

#[test]
fn hex_mesh_welds_adjacent_blocks() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let first = MeshBox {
        origin: [0.0, 0.0, 0.0],
        u: [1.0, 0.0, 0.0],
        v: [0.0, 1.0, 0.0],
        w: [0.0, 0.0, 1.0],
    };
    let second = MeshBox {
        origin: [1.0, 0.0, 0.0],
        ..first
    };

    let a = model.add_hex_mesh(first, 2, 1, 1, Some(material)).unwrap();
    let b = model.add_hex_mesh(second, 2, 1, 1, Some(material)).unwrap();

    assert_eq!(a.nodes_created, 3 * 2 * 2);
    assert_eq!(a.nodes_reused, 0);
    assert_eq!(b.nodes_created, 8, "only the eight non-seam nodes are new");
    assert_eq!(
        b.nodes_reused, 4,
        "the shared 2 × 2 face is welded node for node"
    );
    assert_eq!(model.nodes().len(), 12 + 8, "20, not 24");
    assert_eq!(model.n_solids(), 4);

    let first_nodes: HashSet<NodeId> = model.solid_hex8s()[..2]
        .iter()
        .flat_map(|s| s.nodes)
        .collect();
    let second_nodes: HashSet<NodeId> = model.solid_hex8s()[2..]
        .iter()
        .flat_map(|s| s.nodes)
        .collect();
    let seam: HashSet<NodeId> = first_nodes.intersection(&second_nodes).copied().collect();
    assert_eq!(seam.len(), 4);
    for id in &seam {
        assert!((coords(&model, *id)[0] - 1.0).abs() < 1e-12);
    }
}

// ── 8. Guards ──────────────────────────────────────────────────────────

#[test]
fn mesh_rejects_bad_input() {
    let mut model = EditModel::new();
    let material = steel(&mut model);
    let base = MeshAxes {
        origin: [0.0, 0.0, 0.0],
        u: [1.0, 0.0, 0.0],
        v: [0.0, 1.0, 0.0],
    };
    let revision = model.revision();

    // Parallel u/v: no plane, hence no winding.
    let error = model
        .add_shell_mesh(
            MeshAxes {
                v: [2.0, 0.0, 0.0],
                ..base
            },
            1,
            1,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap_err();
    assert!(matches!(error, EditError::InvalidMeshSpec(_)), "{error:?}");
    assert!(error.message().contains("parallel"), "{}", error.message());

    // Zero-length edge.
    let error = model
        .add_shell_mesh(
            MeshAxes {
                u: [0.0, 0.0, 0.0],
                ..base
            },
            1,
            1,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap_err();
    assert!(matches!(error, EditError::InvalidMeshSpec(_)), "{error:?}");

    // Zero divisions, on both APIs and in every direction.
    for (nu, nv) in [(0, 1), (1, 0)] {
        let error = model
            .add_shell_mesh(base, nu, nv, Some(material), THICKNESS, 5.0 / 6.0)
            .unwrap_err();
        assert!(matches!(error, EditError::InvalidMeshSpec(_)), "{error:?}");
    }
    let block = MeshBox {
        origin: [0.0, 0.0, 0.0],
        u: [1.0, 0.0, 0.0],
        v: [0.0, 1.0, 0.0],
        w: [0.0, 0.0, 1.0],
    };
    for (nu, nv, nw) in [(0, 1, 1), (1, 0, 1), (1, 1, 0)] {
        let error = model
            .add_hex_mesh(block, nu, nv, nw, Some(material))
            .unwrap_err();
        assert!(matches!(error, EditError::InvalidMeshSpec(_)), "{error:?}");
    }

    // Thickness and shear correction reuse the existing shell validators.
    for thickness in [0.0, -0.1, f64::NAN] {
        let error = model
            .add_shell_mesh(base, 1, 1, Some(material), thickness, 5.0 / 6.0)
            .unwrap_err();
        assert!(
            matches!(error, EditError::InvalidShellThickness(_)),
            "{error:?}"
        );
    }
    for shear in [0.0, -0.5, 1.5, f64::INFINITY] {
        let error = model
            .add_shell_mesh(base, 1, 1, Some(material), THICKNESS, shear)
            .unwrap_err();
        assert!(
            matches!(error, EditError::InvalidShearCorrection(_)),
            "{error:?}"
        );
    }

    // Unknown material is refused up front, not stored.
    let error = model
        .add_shell_mesh(base, 1, 1, Some(MaterialId(999)), THICKNESS, 5.0 / 6.0)
        .unwrap_err();
    assert!(matches!(error, EditError::MaterialNotFound(_)), "{error:?}");

    // Node cap: 501 × 501 nodes would be 251 001.
    let error = model
        .add_shell_mesh(base, 500, 500, Some(material), THICKNESS, 5.0 / 6.0)
        .unwrap_err();
    match error {
        EditError::MeshTooLarge {
            nodes, max_nodes, ..
        } => {
            assert_eq!(nodes, 251_001);
            assert_eq!(max_nodes, MESH_MAX_NODES);
        }
        other => panic!("expected MeshTooLarge, got {other:?}"),
    }
    assert!(error.message().contains("limit"), "{}", error.message());

    // An inverted block (w on the −normal side) is refused, not generated
    // with negative-volume elements.
    let error = model
        .add_hex_mesh(
            MeshBox {
                w: [0.0, 0.0, -1.0],
                ..block
            },
            1,
            1,
            1,
            Some(material),
        )
        .unwrap_err();
    assert!(matches!(error, EditError::InvalidMeshSpec(_)), "{error:?}");

    assert_eq!(
        model.revision(),
        revision,
        "no rejected request may touch the model"
    );
    assert_eq!(model.nodes().len(), 0);
    assert_eq!(model.n_shells(), 0);
    assert_eq!(model.n_solids(), 0);
}

// ── 9. Generation is convenience, not a different model ────────────────

/// A 2 × 2 mesh and the same 9 nodes / 4 quads built by hand must solve to
/// exactly the same bits.
#[test]
fn meshed_plate_matches_hand_built() {
    let mut meshed = EditModel::new();
    let material = steel(&mut meshed);
    meshed
        .add_shell_mesh(
            MeshAxes {
                origin: [0.0, 0.0, 0.0],
                u: [2.0, 0.0, 0.0],
                v: [0.0, 2.0, 0.0],
            },
            2,
            2,
            Some(material),
            THICKNESS,
            5.0 / 6.0,
        )
        .unwrap();

    let mut hand = EditModel::new();
    let hand_material = hand.add_material("Steel", E, G, RHO).unwrap();
    let mut grid = Vec::with_capacity(9);
    // Same order as the mesh: i outer (u), j inner (v).
    for i in 0..=2 {
        for j in 0..=2 {
            grid.push(hand.add_node(i as f64, j as f64, 0.0).unwrap());
        }
    }
    for i in 0..2 {
        for j in 0..2 {
            let quad = [
                grid[i * 3 + j],
                grid[(i + 1) * 3 + j],
                grid[(i + 1) * 3 + j + 1],
                grid[i * 3 + j + 1],
            ];
            let shell = hand
                .add_shell(quad, Some(hand_material), THICKNESS)
                .unwrap();
            hand.set_shell_pressure(shell, -5_000.0).unwrap();
        }
    }
    // The meshed model gets the identical pressure load.
    for shell in 0..meshed.n_shells() {
        meshed
            .set_shell_pressure(meshed.shells()[shell].id, -5_000.0)
            .unwrap();
    }

    // Identical nodes, ids and elements before any solve.
    assert_eq!(meshed.nodes().len(), hand.nodes().len());
    for (a, b) in meshed.nodes().iter().zip(hand.nodes()) {
        assert_eq!(a.id, b.id);
        assert_eq!(a.x.to_bits(), b.x.to_bits());
        assert_eq!(a.y.to_bits(), b.y.to_bits());
        assert_eq!(a.z.to_bits(), b.z.to_bits());
    }
    assert_eq!(meshed.shells().len(), hand.shells().len());
    for (a, b) in meshed.shells().iter().zip(hand.shells()) {
        assert_eq!(a.id, b.id);
        assert_eq!(a.nodes, b.nodes);
        assert_eq!(a.thickness.to_bits(), b.thickness.to_bits());
        assert_eq!(a.shear_correction.to_bits(), b.shear_correction.to_bits());
    }

    // Fix the x = 0 edge of both so the plates are stable under pressure.
    for model in [&mut meshed, &mut hand] {
        let edge: Vec<NodeId> = model
            .nodes()
            .iter()
            .filter(|n| n.x == 0.0)
            .map(|n| n.id)
            .collect();
        assert_eq!(edge.len(), 3);
        for node in edge {
            model.set_support(node, SupportSpec::fixed()).unwrap();
        }
    }

    let a = solve(meshed);
    let b = solve(hand);
    assert_eq!(a.0.len(), b.0.len());
    assert_eq!(a.1.len(), b.1.len());
    for (index, (x, y)) in a.0.iter().zip(&b.0).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "displacement {index} is not bit-identical: {x:e} vs {y:e}"
        );
    }
    for (index, (x, y)) in a.1.iter().zip(&b.1).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "reaction {index} is not bit-identical: {x:e} vs {y:e}"
        );
    }
}
