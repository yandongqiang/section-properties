//! Stage B4a-2: contour adapter for the shells of a mixed 3-D frame model.
//!
//! Four gates:
//!
//! 1. `frame_contour_matches_shell_model_field` — a 4×4 plate built
//!    identically in `FrameModel3D` and `ShellModel` produces **bit-identical**
//!    per-node values (0.0 relative difference) and the same `min`/`max`, for
//!    the von Mises, membrane and displacement fields.
//! 2. `shared_node_is_the_mean_of_incident_shells` — a 2×1 mesh: the shared
//!    node equals the unweighted arithmetic mean of the two elements'
//!    values, computed explicitly from `shell_stresses`.
//! 3. `nodes_without_shell_are_flagged_not_zero` — a detached frame node is
//!    `has_shell = false` / `NaN` and is ignored by `finite_range`.
//! 4. `no_shells_is_an_error` and length-mismatch errors.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    Dof3D, FemError, FrameAnalysisResult3D, FrameModel3D, FrameSection3D, ShellAnalysisResult,
    ShellMaterial, ShellModel, frame_shell_displacement_field, frame_shell_membrane_field,
    frame_shell_von_mises_field, shell_displacement_field, shell_von_mises_field,
};

fn steel() -> ShellMaterial {
    ShellMaterial::new(200.0e9, 0.3).unwrap()
}

/// A flat `n × n` plate over `[0,a]²` built identically in both packages, so
/// node/element indices line up: node `j*(n+1)+i`.
fn flat_plate(n: usize, a: f64, t: f64) -> (FrameModel3D, ShellModel) {
    let mut frame = FrameModel3D::new();
    let mut shell = ShellModel::new();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (a * i as f64 / n as f64, a * j as f64 / n as f64);
            assert_eq!(
                frame.add_node(x, y, 0.0).unwrap(),
                shell.add_node(x, y, 0.0).unwrap(),
                "node numbering must match"
            );
        }
    }
    for j in 0..n {
        for i in 0..n {
            let ns = [
                j * (n + 1) + i,
                j * (n + 1) + i + 1,
                (j + 1) * (n + 1) + i + 1,
                (j + 1) * (n + 1) + i,
            ];
            frame.add_shell_quad4(ns, steel(), t).unwrap();
            shell.add_quad4(ns, steel(), t).unwrap();
        }
    }
    (frame, shell)
}

/// Clamped-edge plate with a point load at the centre — transverse `p` plus a
/// quarter of that in-plane (so the membrane field is non-trivial) — built in
/// both packages.
fn clamped_plate(
    n: usize,
    t: f64,
    p: f64,
) -> (
    FrameModel3D,
    FrameAnalysisResult3D,
    ShellModel,
    ShellAnalysisResult,
) {
    let (mut frame, mut shell) = flat_plate(n, 1.0, t);
    for j in 0..=n {
        for i in 0..=n {
            if i == 0 || i == n || j == 0 || j == n {
                let node = j * (n + 1) + i;
                frame.fix_node(node).unwrap();
                shell.fix(node, [true; 6]).unwrap();
            }
        }
    }
    let centre = (n / 2) * (n + 1) + (n / 2);
    let fx = 0.25 * p;
    frame
        .add_nodal_load(centre, fx, 0.0, -p, 0.0, 0.0, 0.0)
        .unwrap();
    shell
        .nodal_load(centre, [fx, 0.0, -p, 0.0, 0.0, 0.0])
        .unwrap();
    let fr = frame.solve().unwrap();
    let sr = shell.solve().unwrap();
    (frame, fr, shell, sr)
}

// ---------------------------------------------------------------------------
// 1. Parity with the ShellModel field builders
// ---------------------------------------------------------------------------

#[test]
fn frame_contour_matches_shell_model_field() {
    let (frame, fr, shell, sr) = clamped_plate(4, 0.05, 1e3);
    assert_eq!(frame.n_nodes(), shell.n_nodes());
    assert_eq!(frame.n_shells(), shell.n_elements());

    // von Mises (membrane) field
    let got = frame_shell_von_mises_field(&frame, &fr).unwrap();
    let want = shell_von_mises_field(&shell, &sr);
    assert_eq!(got.n_nodes(), want.n_nodes());
    assert!(want.max().unwrap() > 0.0, "expected a non-trivial field");
    for node in 0..want.n_nodes() {
        let g = got.value(node).unwrap();
        let w = want.value(node).unwrap();
        assert_eq!(
            g.to_bits(),
            w.to_bits(),
            "node {node}: frame {g:.17e} vs shell model {w:.17e}"
        );
    }
    assert_eq!(got.max, want.max().unwrap());
    assert_eq!(got.min, want.min().unwrap());

    // membrane field: same numbers, explicit name
    let mem = frame_shell_membrane_field(&frame, &fr).unwrap();
    for node in 0..want.n_nodes() {
        assert_eq!(
            mem.value(node).unwrap().to_bits(),
            got.value(node).unwrap().to_bits()
        );
    }

    // displacement magnitude
    let gd = frame_shell_displacement_field(&frame, &fr).unwrap();
    let wd = shell_displacement_field(&shell, &sr);
    for node in 0..wd.n_nodes() {
        let g = gd.value(node).unwrap();
        let w = wd.value(node).unwrap();
        assert_eq!(
            g.to_bits(),
            w.to_bits(),
            "displacement node {node}: frame {g:.17e} vs shell model {w:.17e}"
        );
    }
    assert_eq!(gd.max, wd.max().unwrap());
    assert_eq!(gd.min, wd.min().unwrap());
    println!(
        "von Mises max {:.6e} Pa (min {:.3e}); |u| max {:.6e} m — exact match",
        got.max, got.min, gd.max
    );
}

// ---------------------------------------------------------------------------
// 2. Averaging at a shared node
// ---------------------------------------------------------------------------

#[test]
fn shared_node_is_the_mean_of_incident_shells() {
    // 2×1 mesh: nodes 0,1,2 in row y=0 and 3,4,5 in row y=1.  Elements are
    // [0,1,4,3] and [1,2,5,4], sharing nodes 1 and 4.
    let mut frame = FrameModel3D::new();
    let mut shell = ShellModel::new();
    for j in 0..=1 {
        for i in 0..=2 {
            let (x, y) = (0.5 * i as f64, j as f64);
            assert_eq!(
                frame.add_node(x, y, 0.0).unwrap(),
                shell.add_node(x, y, 0.0).unwrap()
            );
        }
    }
    for (a, b, c, d) in [(0usize, 1usize, 4usize, 3usize), (1, 2, 5, 4)] {
        frame.add_shell_quad4([a, b, c, d], steel(), 0.05).unwrap();
        shell.add_quad4([a, b, c, d], steel(), 0.05).unwrap();
    }
    // Clamp the left edge, load the far corner both in-plane and transversely:
    // the two elements then carry genuinely different stress states.
    for j in 0..=1 {
        let node = j * 3;
        frame.fix_node(node).unwrap();
        shell.fix(node, [true; 6]).unwrap();
    }
    let load = [1000.0, 0.0, -500.0, 0.0, 0.0, 0.0];
    frame
        .add_nodal_load(2, load[0], load[1], load[2], load[3], load[4], load[5])
        .unwrap();
    shell.nodal_load(2, load).unwrap();
    let fr = frame.solve().unwrap();
    let stresses = frame.shell_stresses(&fr).unwrap();
    assert_eq!(stresses.len(), 2);

    let field = frame_shell_von_mises_field(&frame, &fr).unwrap();

    // Element-local node index of a global node, per element.
    let local_index = |elem: usize, node: usize| -> usize {
        frame
            .shell(elem)
            .unwrap()
            .nodes
            .iter()
            .position(|&n| n == node)
            .unwrap()
    };

    for shared in [1usize, 4] {
        let v0 = stresses[0].membrane[local_index(0, shared)].von_mises();
        let v1 = stresses[1].membrane[local_index(1, shared)].von_mises();
        assert!(
            (v0 - v1).abs() > 1e-6 * v0.abs().max(v1.abs()),
            "the two elements must differ at node {shared}: {v0:.6e} vs {v1:.6e}"
        );
        let mean = (v0 + v1) / 2.0;
        let got = field.value(shared).unwrap();
        assert_eq!(
            got.to_bits(),
            mean.to_bits(),
            "node {shared}: contour {got:.17e} vs mean {mean:.17e} \
             (elements {v0:.17e} / {v1:.17e})"
        );
        println!("node {shared}: {v0:.6e} / {v1:.6e} → mean {got:.6e}");
    }

    // A corner node belongs to one element only: its value is that element's.
    let v = stresses[0].membrane[local_index(0, 0)].von_mises();
    assert_eq!(field.value(0).unwrap().to_bits(), v.to_bits());
}

// ---------------------------------------------------------------------------
// 3. Nodes without an incident shell
// ---------------------------------------------------------------------------

#[test]
fn nodes_without_shell_are_flagged_not_zero() {
    // One quad, clamped along its left edge, loaded at the right edge, plus a
    // **detached frame node** (index 4) whose displacement is huge compared
    // with the plate's, so including it would visibly corrupt `max`.
    let mut m = FrameModel3D::new();
    for (x, y) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
        m.add_node(x, y, 0.0).unwrap();
    }
    m.add_shell_quad4([0, 1, 2, 3], steel(), 0.05).unwrap();
    let detached = m.add_node(5.0, 0.0, 0.0).unwrap();
    assert_eq!(detached, 4);
    let section = FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap();
    let attached = disconnected_node(&m);
    m.add_member(0, attached, section, [0.0, 1.0, 0.0]).unwrap();
    for node in [0usize, 3] {
        m.fix_node(node).unwrap();
    }
    m.add_nodal_load(1, 0.0, 0.0, -100.0, 0.0, 0.0, 0.0)
        .unwrap();
    m.add_nodal_load(2, 0.0, 0.0, -100.0, 0.0, 0.0, 0.0)
        .unwrap();
    m.fix_dof(detached, Dof3D::Ux, 1.0).unwrap();
    m.fix_dof(detached, Dof3D::Uz, 0.0).unwrap();
    m.fix_dof(detached, Dof3D::Uy, 0.0).unwrap();
    for d in [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(detached, d, 0.0).unwrap();
    }

    let r = m.solve().unwrap();
    let field = frame_shell_displacement_field(&m, &r).unwrap();
    assert_eq!(field.len(), 5);

    // The detached node is flagged, not zero.
    assert!(!field.has_shell[4]);
    assert!(field.values[4].is_nan(), "detached node must be NaN");
    assert_eq!(field.value(4), None);

    // ... and every shell node carries the |u| of its own node.
    let mut expected_max = 0.0_f64;
    for node in 0..4 {
        assert!(field.has_shell[node]);
        let b = 6 * node;
        let want = (r.displacements[b].powi(2)
            + r.displacements[b + 1].powi(2)
            + r.displacements[b + 2].powi(2))
        .sqrt();
        assert_eq!(field.value(node).unwrap().to_bits(), want.to_bits());
        expected_max = expected_max.max(want);
    }
    assert_eq!(field.finite_range().unwrap().1, expected_max);
    assert_eq!(field.max, expected_max);
    assert!(field.max < 0.5, "the 1 m offset must not leak in");
    println!(
        "detached |u| = {:.3e} (ignored); shell |u| max = {:.6e}",
        r.displacements[6 * 4],
        field.max
    );

    // The von Mises field obeys the same policy (zero membrane outside the
    // shell anyway, so the flag is what makes the difference).
    let vm = frame_shell_von_mises_field(&m, &r).unwrap();
    assert!(!vm.has_shell[4]);
    assert!(vm.values[4].is_nan());
    assert!(vm.finite_range().is_some());
}

/// Node index of the only node outside the quad — a helper that fails loudly
/// if the mesh ever changes.
fn disconnected_node(m: &FrameModel3D) -> usize {
    (0..m.n_nodes())
        .find(|&n| m.shells().iter().all(|s| !s.nodes.contains(&n)))
        .expect("a node without a shell must exist")
}

// ---------------------------------------------------------------------------
// 4. Error paths
// ---------------------------------------------------------------------------

#[test]
fn no_shells_is_an_error() {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.0, 1.0).unwrap();
    let section = FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap();
    m.add_member(a, b, section, [0.0, 1.0, 0.0]).unwrap();
    m.fix_node(a).unwrap();
    m.add_nodal_load(b, 1e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();

    for err in [
        frame_shell_von_mises_field(&m, &r).unwrap_err(),
        frame_shell_membrane_field(&m, &r).unwrap_err(),
        frame_shell_displacement_field(&m, &r).unwrap_err(),
    ] {
        match &err {
            FemError::InvalidInput(msg) => {
                assert!(msg.contains("no shell"), "error must say why: {msg}")
            }
            other => panic!("unexpected error {other:?}"),
        }
    }
}

#[test]
fn mismatched_result_length_is_an_error() {
    let (frame, _, _, _) = clamped_plate(2, 0.05, 1e3);
    // A result from a different mesh is not accepted.
    let mut smaller = FrameModel3D::new();
    for (x, y) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
        smaller.add_node(x, y, 0.0).unwrap();
    }
    smaller
        .add_shell_quad4([0, 1, 2, 3], steel(), 0.05)
        .unwrap();
    for node in 0..4 {
        smaller.fix_node(node).unwrap();
    }
    let big_result = frame.solve().unwrap();
    assert_eq!(frame.n_nodes(), 9);
    assert_eq!(smaller.n_nodes(), 4);

    for err in [
        frame_shell_von_mises_field(&smaller, &big_result).unwrap_err(),
        frame_shell_membrane_field(&smaller, &big_result).unwrap_err(),
        frame_shell_displacement_field(&smaller, &big_result).unwrap_err(),
    ] {
        match &err {
            FemError::InvalidInput(msg) => {
                assert!(msg.contains("nodes"), "error must report the shape: {msg}")
            }
            other => panic!("unexpected error {other:?}"),
        }
    }
}
