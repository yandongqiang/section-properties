//! 3-D load cases, combinations, and exact superposition.
//!
//! Every comparison here is against an **independent** solve of the merged
//! loading (or against hand arithmetic), never against a re-derivation of the
//! implementation.

#![allow(non_snake_case)]

use structural_analysis::{
    FemError, FrameAnalysisResult3D, FrameLoadCase3D, FrameLoadCombination3D, FrameMemberLoad,
    FrameModel3D, FrameSection3D,
};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 1e-6, 2e-6, 3e-6).unwrap()
}

const REF: [f64; 3] = [0.0, 0.0, 1.0];
/// Reference vector for **vertical** members (global z axis); `REF` would be
/// parallel to their axis.
const REF_COLUMN: [f64; 3] = [1.0, 0.0, 0.0];

/// A one-bay, one-storey 3-D portal:
///
/// ```text
///      1 ──────── 2        z = 3
///      │          │
///      0 ──────── 3        z = 0      (0 and 3 fully fixed)
/// ```
fn portal() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(0.0, 0.0, 3.0).unwrap();
    let n2 = m.add_node(5.0, 0.0, 3.0).unwrap();
    let n3 = m.add_node(5.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, section(), REF_COLUMN).unwrap();
    m.add_member(n1, n2, section(), REF).unwrap();
    m.add_member(n2, n3, section(), REF_COLUMN).unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n3).unwrap();
    m
}

fn assert_close(actual: &[f64], expected: &[f64], tol: f64, label: &str) {
    assert_eq!(
        actual.len(),
        expected.len(),
        "{label}: length mismatch ({} vs {})",
        actual.len(),
        expected.len()
    );
    for (i, (&a, &e)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (a - e).abs() <= tol * (1.0 + e.abs()),
            "{label}[{i}]: got {a}, expected {e} (tol {tol:e})"
        );
    }
}

fn end_forces(r: &FrameAnalysisResult3D) -> Vec<f64> {
    r.member_end_forces.iter().flatten().copied().collect()
}

fn spring_forces(r: &FrameAnalysisResult3D) -> Vec<f64> {
    r.spring_forces.iter().flatten().copied().collect()
}

fn comparison_against(
    result: &FrameAnalysisResult3D,
    expected: &FrameAnalysisResult3D,
    tol: f64,
    label: &str,
) {
    assert_close(
        &result.displacements,
        &expected.displacements,
        tol,
        &format!("{label}.displacements"),
    );
    assert_close(
        &result.reactions,
        &expected.reactions,
        tol,
        &format!("{label}.reactions"),
    );
    assert_close(
        &end_forces(result),
        &end_forces(expected),
        tol,
        &format!("{label}.member_end_forces"),
    );
    assert_close(
        &spring_forces(result),
        &spring_forces(expected),
        tol,
        &format!("{label}.spring_forces"),
    );
    assert_close(
        &result.ground_spring_forces,
        &expected.ground_spring_forces,
        tol,
        &format!("{label}.ground_spring_forces"),
    );
}

// ---------------------------------------------------------------------------
// 1. superposition == one direct solve of the merged loading
// ---------------------------------------------------------------------------

#[test]
fn combination_superposition_matches_direct_solve() {
    let mut dead = FrameLoadCase3D::new("DL");
    dead.add_nodal_load(1, 2, -8.0e3).unwrap(); // downward at the left knee
    dead.add_member_load(FrameMemberLoad::UniformZ {
        member_idx: 1,
        q_z: -4.0e3,
    })
    .unwrap();

    let mut live = FrameLoadCase3D::new("LL");
    live.add_nodal_load(2, 1, 3.0e3).unwrap(); // lateral
    live.add_member_load(FrameMemberLoad::PointLoad {
        member_idx: 0,
        xi: 0.5,
        f_x: 0.0,
        f_y: -6.0e3,
        f_z: 0.0,
    })
    .unwrap();

    let model = portal();
    let prepared = model.prepare().unwrap();
    let dead_r = prepared.solve_case(&dead).unwrap().result;
    let live_r = prepared.solve_case(&live).unwrap().result;

    let mut combo = FrameLoadCombination3D::new("1.35D+1.4L");
    combo.add_term(0, 1.35).unwrap();
    combo.add_term(1, 1.4).unwrap();

    let by_superposition =
        FrameAnalysisResult3D::superpose(&[(&dead_r, 1.35), (&live_r, 1.4)]).unwrap();
    let by_combination = prepared
        .solve_combination(&combo, &[dead.clone(), live.clone()])
        .unwrap()
        .result;

    // Independent reference: one model with the merged loading, solved from
    // scratch through the ordinary path.
    let mut merged_model = portal();
    // Nodal part of the merge.
    merged_model
        .add_nodal_load(1, 0.0, 0.0, 1.35 * -8.0e3, 0.0, 0.0, 0.0)
        .unwrap();
    merged_model
        .add_nodal_load(2, 0.0, 1.4 * 3.0e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    // Member part of the merge.
    merged_model
        .add_member_load(FrameMemberLoad::UniformZ {
            member_idx: 1,
            q_z: 1.35 * -4.0e3,
        })
        .unwrap();
    merged_model
        .add_member_load(FrameMemberLoad::PointLoad {
            member_idx: 0,
            xi: 0.5,
            f_x: 0.0,
            f_y: 1.4 * -6.0e3,
            f_z: 0.0,
        })
        .unwrap();
    let direct = merged_model.solve().unwrap();

    comparison_against(&by_superposition, &direct, 1e-9, "superpose");
    comparison_against(&by_combination, &direct, 1e-9, "combination");

    // Sanity: the combination is not trivially zero.
    let max_u = direct
        .displacements
        .iter()
        .fold(0.0f64, |a, b| a.max(b.abs()));
    assert!(max_u > 1e-12, "reference solve produced no displacement");
}

// ---------------------------------------------------------------------------
// 2. topology mismatches are rejected
// ---------------------------------------------------------------------------

#[test]
fn superpose_rejects_incompatible_topology() {
    let full = portal().solve().unwrap();

    // (a) different member count
    let mut fewer = FrameModel3D::new();
    let n0 = fewer.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = fewer.add_node(0.0, 0.0, 3.0).unwrap();
    fewer.add_member(n0, n1, section(), REF_COLUMN).unwrap();
    fewer.fix_node(n0).unwrap();
    let fewer_r = fewer.solve().unwrap();
    let err = FrameAnalysisResult3D::superpose(&[(&full, 1.0), (&fewer_r, 1.0)]).unwrap_err();
    assert!(
        matches!(err, FemError::InvalidInput(_)),
        "different member count must be InvalidInput, got {err:?}"
    );

    // (b) same geometry, different member ref_vec (different local axes)
    let mut rotated = FrameModel3D::new();
    let r0 = rotated.add_node(0.0, 0.0, 0.0).unwrap();
    let r1 = rotated.add_node(0.0, 0.0, 3.0).unwrap();
    let r2 = rotated.add_node(5.0, 0.0, 3.0).unwrap();
    let r3 = rotated.add_node(5.0, 0.0, 0.0).unwrap();
    rotated.add_member(r0, r1, section(), REF_COLUMN).unwrap();
    // The beam runs along global x; [0, 1, 0] is perpendicular to it, so the
    // model is valid — but its local y/z axes are swapped relative to REF.
    rotated
        .add_member(r1, r2, section(), [0.0, 1.0, 0.0])
        .unwrap();
    rotated.add_member(r2, r3, section(), REF_COLUMN).unwrap();
    rotated.fix_node(r0).unwrap();
    rotated.fix_node(r3).unwrap();
    let rotated_r = rotated.solve().unwrap();

    let err = FrameAnalysisResult3D::superpose(&[(&full, 1.0), (&rotated_r, 1.0)]).unwrap_err();
    assert!(
        matches!(err, FemError::InvalidInput(_)),
        "different ref_vec must be InvalidInput, got {err:?}"
    );

    // Same topology still works.
    assert!(FrameAnalysisResult3D::superpose(&[(&full, 1.0), (&full, 1.0)]).is_ok());
}

// ---------------------------------------------------------------------------
// 3. argument validation
// ---------------------------------------------------------------------------

#[test]
fn superpose_rejects_non_finite_factor() {
    let r = portal().solve().unwrap();
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let err = FrameAnalysisResult3D::superpose(&[(&r, 1.0), (&r, bad)]).unwrap_err();
        assert!(
            matches!(err, FemError::InvalidInput(_)),
            "factor {bad} must be InvalidInput, got {err:?}"
        );
    }
}

#[test]
fn superpose_rejects_empty_terms() {
    let err = FrameAnalysisResult3D::superpose(&[]).unwrap_err();
    assert!(
        matches!(err, FemError::InvalidInput(_)),
        "empty terms must be InvalidInput, got {err:?}"
    );
}

// ---------------------------------------------------------------------------
// 4. pure arithmetic — exact, tolerance zero
// ---------------------------------------------------------------------------

fn synthetic(scale: f64) -> FrameAnalysisResult3D {
    FrameAnalysisResult3D {
        displacements: (0..12).map(|i| scale * (i as f64 + 1.0)).collect(),
        reactions: (0..12).map(|i| -scale * (i as f64 + 1.0) / 4.0).collect(),
        member_end_forces: vec![
            std::array::from_fn(|k| scale * (k as f64 + 1.0)),
            std::array::from_fn(|k| scale * (k as f64 + 1.0)),
        ],
        spring_forces: vec![std::array::from_fn(|k| scale / (k as f64 + 1.0))],
        ground_spring_forces: vec![scale, -scale],
        node_coords: vec![(0.0, 0.0, 0.0), (1.0, 2.0, 3.0)],
        member_nodes: vec![(0, 1), (1, 0)],
        member_ref_vecs: vec![[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
        constrained_dofs: vec![(0, 0), (0, 1)],
        n_nodes: 2,
        n_members: 2,
    }
}

#[test]
fn superpose_is_exact_weighted_sum() {
    let a = synthetic(1.5);
    let b = synthetic(3.5);
    let s = FrameAnalysisResult3D::superpose(&[(&a, 2.0), (&b, 4.0)]).unwrap();

    // All operands are binary-exact: 2·1.5 + 4·3.5 = 17.0 exactly.
    for (i, (&got, &ra)) in s.displacements.iter().zip(&a.displacements).enumerate() {
        let expected = 2.0 * ra + 4.0 * b.displacements[i];
        assert_eq!(got, expected, "displacements[{i}]");
    }
    for (i, (&got, &ra)) in s.reactions.iter().zip(&a.reactions).enumerate() {
        let expected = 2.0 * ra + 4.0 * b.reactions[i];
        assert_eq!(got, expected, "reactions[{i}]");
    }
    for m in 0..a.member_end_forces.len() {
        for k in 0..12 {
            let expected = 2.0 * a.member_end_forces[m][k] + 4.0 * b.member_end_forces[m][k];
            assert_eq!(s.member_end_forces[m][k], expected, "end[{m}][{k}]");
        }
    }
    for m in 0..a.spring_forces.len() {
        for k in 0..6 {
            let expected = 2.0 * a.spring_forces[m][k] + 4.0 * b.spring_forces[m][k];
            assert_eq!(s.spring_forces[m][k], expected, "spring[{m}][{k}]");
        }
    }
    for i in 0..a.ground_spring_forces.len() {
        let expected = 2.0 * a.ground_spring_forces[i] + 4.0 * b.ground_spring_forces[i];
        assert_eq!(s.ground_spring_forces[i], expected, "ground[{i}]");
    }

    // Metadata is copied from the first term.
    assert_eq!(s.node_coords, a.node_coords);
    assert_eq!(s.member_nodes, a.member_nodes);
    assert_eq!(s.member_ref_vecs, a.member_ref_vecs);
    assert_eq!(s.constrained_dofs, a.constrained_dofs);
    assert_eq!(s.n_nodes, a.n_nodes);
    assert_eq!(s.n_members, a.n_members);

    // A single unit term is the identity.
    let id = FrameAnalysisResult3D::superpose(&[(&a, 1.0)]).unwrap();
    assert_eq!(id.displacements, a.displacements);
    assert_eq!(id.member_end_forces, a.member_end_forces);
}
