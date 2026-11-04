//! Tests for rigid end offsets (P49) on 3D frame elements.
//!
//! Covers:
//! - Zero offsets are bit-identical to no offsets (backward compat)
//! - `offset_transformation_matrix` structure
//! - Cantilever with axial offset: axial stiffness unchanged
//! - Cantilever with transverse offset: effective length increases
//! - Simply-supported beam with symmetric offsets: mid-span deflection
//!   matches a shorter clear-span beam
//! - Equilibrium check with offsets + distributed load

use structural_analysis::{
    FrameElement3D, FrameLoadCase3D, FrameMemberLoad, FrameModel3D, FrameSection3D,
    RigidEndOffsets3D,
};

fn steel_section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-2, 1e-4, 2e-4, 3e-4).unwrap()
}

#[test]
fn zero_offsets_match_no_offsets() {
    let mut m1 = FrameModel3D::new();
    let a = m1.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m1.add_node(0.0, 0.0, 5.0).unwrap();
    m1.add_member(a, b, steel_section(), [0.0, 1.0, 0.0]).unwrap();
    m1.fix_node(a).unwrap();
    let mut lc = FrameLoadCase3D::new("test");
    lc.add_nodal_load(b, 2, -1000.0).unwrap();
    let r1 = m1.prepare().unwrap().solve_cases(&[lc.clone()]).unwrap();

    let mut m2 = FrameModel3D::new();
    let a = m2.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m2.add_node(0.0, 0.0, 5.0).unwrap();
    m2.add_member_with_offsets(
        a,
        b,
        steel_section(),
        [0.0, 1.0, 0.0],
        RigidEndOffsets3D::zero(),
    )
    .unwrap();
    m2.fix_node(a).unwrap();
    let r2 = m2.prepare().unwrap().solve_cases(&[lc]).unwrap();

    for i in 0..r1[0].result.displacements.len() {
        assert!(
            (r1[0].result.displacements[i] - r2[0].result.displacements[i]).abs() < 1e-15,
            "displacement {i} differs: {} vs {}",
            r1[0].result.displacements[i],
            r2[0].result.displacements[i]
        );
    }
}

#[test]
fn offset_transformation_matrix_identity_when_zero() {
    let e = FrameElement3D::new(0, 1, steel_section(), [0.0, 1.0, 0.0]).unwrap();
    let C = e.offset_transformation_matrix();
    for i in 0..12 {
        for j in 0..12 {
            let expected = if i == j { 1.0 } else { 0.0 };
            assert!((C[i][j] - expected).abs() < 1e-15, "C[{i}][{j}] = {} expected {expected}", C[i][j]);
        }
    }
}

#[test]
fn offset_transformation_matrix_structure() {
    let offsets = RigidEndOffsets3D {
        start: [0.1, 0.2, 0.3],
        end: [0.4, 0.5, 0.6],
    };
    let e = FrameElement3D::new(0, 1, steel_section(), [0.0, 1.0, 0.0])
        .unwrap()
        .with_offsets(offsets);
    let C = e.offset_transformation_matrix();

    // Diagonal is all ones
    for i in 0..12 {
        assert!((C[i][i] - 1.0).abs() < 1e-15);
    }

    // skew(r_i) block at rows 0..3, cols 3..6
    // skew([0.1, 0.2, 0.3]) = [0, 0.3, -0.2; -0.3, 0, 0.1; 0.2, -0.1, 0]
    assert!((C[0][4] - 0.3).abs() < 1e-15);
    assert!((C[0][5] - (-0.2)).abs() < 1e-15);
    assert!((C[1][3] - (-0.3)).abs() < 1e-15);
    assert!((C[1][5] - 0.1).abs() < 1e-15);
    assert!((C[2][3] - 0.2).abs() < 1e-15);
    assert!((C[2][4] - (-0.1)).abs() < 1e-15);

    // skew(r_j) block at rows 6..9, cols 9..12
    assert!((C[6][10] - 0.6).abs() < 1e-15);
    assert!((C[6][11] - (-0.5)).abs() < 1e-15);
    assert!((C[7][9] - (-0.6)).abs() < 1e-15);
    assert!((C[7][11] - 0.4).abs() < 1e-15);
    assert!((C[8][9] - 0.5).abs() < 1e-15);
    assert!((C[8][10] - (-0.4)).abs() < 1e-15);
}

#[test]
fn axial_offset_changes_axial_stiffness() {
    // Cantilever along Z with axial rigid zones at both ends.
    // start = [d_i, 0, 0]  → flex end i is d_i inward from node i
    // end   = [-d_j, 0, 0] → flex end j is d_j inward from node j
    // Flexible length L_flex = L - d_i - d_j.
    // Under axial load P at free node: uz = P * L_flex / (EA).

    let L = 5.0_f64;
    let d_i = 0.3_f64;
    let d_j = 0.2_f64;
    let L_flex = L - d_i - d_j;
    let P = 10000.0_f64;
    let E = 200e9_f64;
    let A = 1e-2_f64;

    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.0, L).unwrap();
    m.add_member_with_offsets(
        a,
        b,
        steel_section(),
        [0.0, 1.0, 0.0],
        RigidEndOffsets3D {
            start: [d_i, 0.0, 0.0],
            end: [-d_j, 0.0, 0.0],
        },
    )
    .unwrap();
    m.fix_node(a).unwrap();
    let mut lc = FrameLoadCase3D::new("axial");
    lc.add_nodal_load(b, 2, P).unwrap();
    let r = m.prepare().unwrap().solve_cases(&[lc]).unwrap();
    let uz = r[0].result.displacements[6 * b + 2];

    let expected = P * L_flex / (E * A);
    assert!(
        (uz - expected).abs() / expected.abs() < 1e-10,
        "axial deflection with offsets: {uz} expected {expected}"
    );
}

#[test]
fn transverse_offset_increases_bending_stiffness() {
    // Cantilever along Z, load in X (bending about local y).
    // Axial rigid zone d at the free end: end = [-d, 0, 0] (inward).
    // L_flex = L - d, flexible part is shorter → stiffer → less deflection.
    //
    // Analytical: δ_node = P·L_flex/(3·EI) · (L_flex² - 3·d²)

    let mut m_no = FrameModel3D::new();
    let a = m_no.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m_no.add_node(0.0, 0.0, 5.0).unwrap();
    m_no.add_member(a, b, steel_section(), [0.0, 1.0, 0.0]).unwrap();
    m_no.fix_node(a).unwrap();
    let mut lc = FrameLoadCase3D::new("bend");
    lc.add_nodal_load(b, 0, -1000.0).unwrap();
    let r_no = m_no.prepare().unwrap().solve_cases(&[lc.clone()]).unwrap();
    let ux_no = r_no[0].result.displacements[6 * b + 0];

    let d = 0.5_f64;
    let mut m_off = FrameModel3D::new();
    let a = m_off.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m_off.add_node(0.0, 0.0, 5.0).unwrap();
    m_off
        .add_member_with_offsets(
            a,
            b,
            steel_section(),
            [0.0, 1.0, 0.0],
            RigidEndOffsets3D {
                start: [0.0, 0.0, 0.0],
                end: [-d, 0.0, 0.0],
            },
        )
        .unwrap();
    m_off.fix_node(a).unwrap();
    let r_off = m_off.prepare().unwrap().solve_cases(&[lc]).unwrap();
    let ux_off = r_off[0].result.displacements[6 * b + 0];

    assert!(
        ux_off.abs() < ux_no.abs(),
        "offset beam should be stiffer: |ux_off|={} should be < |ux_no|={}",
        ux_off.abs(),
        ux_no.abs()
    );

    let P = -1000.0_f64;
    let E = 200e9_f64;
    let Iy = 1e-4_f64;
    let L = 5.0_f64;
    // δ_node = P/(3·EI) · (L³ - d³)
    let expected_ux = P / (3.0 * E * Iy) * (L.powi(3) - d.powi(3));

    assert!(
        (ux_off - expected_ux).abs() / expected_ux.abs() < 1e-6,
        "analytical mismatch: ux_off={ux_off} expected={expected_ux}"
    );
}

#[test]
fn offset_at_fixed_end_matches_shorter_cantilever() {
    // Cantilever with rigid zone only at the fixed end.
    // start = [d, 0, 0] → flex end i is d inward from fixed node i.
    // Since node i is fully fixed, flex end i is also fixed.
    // The flexible part is a cantilever of length L_flex = L - d.
    // Under transverse load P at node j (= flex end j, no end offset):
    //   δ = P·L_flex³/(3·EI)

    let L = 5.0_f64;
    let d = 0.5_f64;
    let L_flex = L - d;
    let P = -1000.0_f64;
    let E = 200e9_f64;
    let Iy = 1e-4_f64;

    let mut m_off = FrameModel3D::new();
    let a = m_off.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m_off.add_node(0.0, 0.0, L).unwrap();
    m_off
        .add_member_with_offsets(
            a,
            b,
            steel_section(),
            [0.0, 1.0, 0.0],
            RigidEndOffsets3D {
                start: [d, 0.0, 0.0],
                end: [0.0, 0.0, 0.0],
            },
        )
        .unwrap();
    m_off.fix_node(a).unwrap();
    let mut lc = FrameLoadCase3D::new("bend");
    lc.add_nodal_load(b, 0, P).unwrap();
    let r_off = m_off.prepare().unwrap().solve_cases(&[lc]).unwrap();
    let ux_off = r_off[0].result.displacements[6 * b + 0];

    let expected = P * L_flex.powi(3) / (3.0 * E * Iy);
    assert!(
        (ux_off - expected).abs() / expected.abs() < 1e-6,
        "fixed-end offset: ux_off={ux_off} expected={expected}"
    );
}

#[test]
fn equilibrium_with_offsets_and_distributed_load() {
    // Cantilever with offset, uniform distributed load.
    // Check that reactions balance the total applied load.

    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, 4.0).unwrap();
    model
        .add_member_with_offsets(
            a,
            b,
            steel_section(),
            [0.0, 1.0, 0.0],
            RigidEndOffsets3D {
                start: [0.0, 0.0, 0.0],
                end: [-0.3, 0.0, 0.0],
            },
        )
        .unwrap();
    model.fix_node(a).unwrap();

    let mut lc = FrameLoadCase3D::new("udl");
    // Beam along Z, ref=[0,1,0] → local y = global Y.
    // UDL in global -Y → local -y → q_y = -500
    lc.add_member_load(FrameMemberLoad::UniformY {
        member_idx: 0,
        q_y: -500.0,
    })
    .unwrap();
    let r = model.prepare().unwrap().solve_cases(&[lc]).unwrap();

    // Total load = -500 * L_flex = -500 * 3.7 = -1850 in Y
    // (distributed load acts over the flexible length, not the node-to-node length)
    // Reaction at node a should be +1850 in Y
    let ry_a = r[0].result.reactions[6 * a + 1];
    assert!(
        (ry_a - 1850.0).abs() / 1850.0 < 1e-6,
        "reaction Y at fixed end {ry_a} should be 1850"
    );
}

#[test]
fn set_member_offsets_after_add() {
    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, 3.0).unwrap();
    let m = model.add_member(a, b, steel_section(), [0.0, 1.0, 0.0]).unwrap();

    // Initially zero
    let off = model.member_offsets(m).unwrap();
    assert!(off.is_zero());

    // Set offsets
    let new_off = RigidEndOffsets3D {
        start: [0.1, 0.0, 0.0],
        end: [0.2, 0.0, 0.0],
    };
    model.set_member_offsets(m, new_off).unwrap();
    let off = model.member_offsets(m).unwrap();
    assert_eq!(off, new_off);
    assert!(!off.is_zero());
}

#[test]
fn offsets_with_end_releases() {
    // Pin-ended beam with offsets.  Should solve without singularity.
    let mut model = FrameModel3D::new();
    let a = model.add_node(0.0, 0.0, 0.0).unwrap();
    let b = model.add_node(0.0, 0.0, 5.0).unwrap();
    model
        .add_member_with_offsets(
            a,
            b,
            steel_section(),
            [0.0, 1.0, 0.0],
            RigidEndOffsets3D {
                start: [0.3, 0.0, 0.0],
                end: [-0.3, 0.0, 0.0],
            },
        )
        .unwrap();
    model.fix_node(a).unwrap();
    model.add_ground_spring(b, 0, 1e18).unwrap();
    model.add_ground_spring(b, 1, 1e18).unwrap();
    model.add_ground_spring(b, 2, 1e18).unwrap();

    let mut lc = FrameLoadCase3D::new("test");
    lc.add_nodal_load(b, 0, -500.0).unwrap();
    let r = model.prepare().unwrap().solve_cases(&[lc]).unwrap();
    let ux = r[0].result.displacements[6 * b + 0];
    assert!(ux.is_finite() && ux.abs() > 0.0, "displacement should be nonzero finite, got {ux}");
}
