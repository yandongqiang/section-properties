//! Stage B4a-4: 3-DOF solid elements in the mixed 3-D frame assembly, via the
//! per-node DOF registry (`DofMap`).
//!
//! Nine acceptance gates:
//!
//! 1. `frame_only_subset_is_bit_identical` — adding solid support must not
//!    perturb a frame-only model by a single bit.  The reference values are
//!    the ones captured in `mixed_shell_frame.rs` at HEAD `3e79338` (before
//!    `frame3d.rs` was touched); they are re-used verbatim here.
//! 2. `solid_only_model_matches_solid_model` — solids-only `FrameModel3D`
//!    models reproduce `SolidModel` on the same meshes (Tet4 and Hex8).
//! 3. `solid_patch_test` — an exact linear displacement field prescribed on
//!    the boundary of a Tet4 block is reproduced in the interior, and the
//!    recovered stress matches `E·ε`.
//! 4. `reaction_equals_applied_load_solid` — global force/moment equilibrium
//!    of a model carrying a nodal load **and** a solid body load.
//! 5. `frame_solid_shared_node_continuity` — a member framing into a Tet4
//!    node shares the node, conserves work, and splits the strain energy with
//!    the solid; the rigid-body variant produces no reactions.
//! 6. `mixed_dof_numbering_is_the_identity_without_solids` — the `DofMap` is
//!    exactly `6n+d` for a frame+shell model, and the compacted numbering of a
//!    solid model is deterministic.
//! 7. `solid_load_flows_through_prepared_cases` — `prepare().solve_case()`
//!    agrees with the direct solve for solid body loads.
//! 8. `modal_and_buckling_refuse_solids` — solids carry no lumped mass and no
//!    geometric stiffness.
//! 9. `solid_validation_rejects_bad_geometry_and_dof_conflicts` — inverted
//!    Tet4, duplicated Hex8 node, and a solid node referenced by a frame
//!    member (the DOF conflict).

#![allow(non_snake_case)]
#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    Dof3D, DofMap, FemError, FrameAnalysisResult3D, FrameModel3D, FrameSection3D,
    FrameSolidLoad, NodeDofSet, SolidMaterial, SolidModel,
    solid_element_body_load, solid_element_global_stiffness,
};

fn steel() -> SolidMaterial {
    SolidMaterial::new(200.0e9, 0.3).unwrap()
}

/// A soft solid material, so a stocky steel member can carry a comparable
/// share of the strain energy in the continuity test.
fn soft_solid() -> SolidMaterial {
    SolidMaterial::new(1.0e6, 0.3).unwrap()
}

fn phase134_section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

fn max_abs(v: &[f64]) -> f64 {
    v.iter().fold(0.0_f64, |a, b| a.max(b.abs()))
}

// ---------------------------------------------------------------------------
// 1. Frame-only bit-exactness gate (captured at HEAD 3e79338, re-used verbatim
//    from mixed_shell_frame.rs)
// ---------------------------------------------------------------------------

// (a) `tests/frame3d.rs::phase134_cantilever_bending_xy`: cantilever along +x,
// fixed at node 0, tip load fy = 1e3 N.
const CANT_U: [u64; 12] = [
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x3f5b4e81b4e81b4f,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x3f647ae147ae147b,
];
const CANT_R: [u64; 12] = [
    0x0000000000000000,
    0xc08f400000000004,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0xc08f400000000002,
    0x0000000000000000,
    0x3d60000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0xbd50000000000000,
];
const CANT_F: [u64; 12] = [
    0x0000000000000000,
    0xc08f400000000004,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0xc08f400000000002,
    0x0000000000000000,
    0x408f400000000004,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0xbd50000000000000,
];

// (b) three-member portal frame: a(0,0,0)-b(0,0,3)-c(4,0,3)-d(4,0,0), both
// bases fixed, loads (1e4,0,0) at b and (2e3,-5e3,0) at c.
const PORTAL_U: [u64; 24] = [
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x3faabe467077f230,
    0xbfb1e5b90c545ab0,
    0x3f0cf172aba0303e,
    0x3fa547eb50e3aa3d,
    0x3f8935e763e79976,
    0xbf9136f6c41c7e4b,
    0x3faab3cc408fcc3a,
    0xbfc3d9f046a29f76,
    0xbf0cf172aba0303e,
    0x3fb228d7245af7af,
    0x3f8926aa06f30526,
    0xbf9136f6c41c7e4a,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
];
const PORTAL_R: [u64; 24] = [
    0xc0b7733ace7eb588,
    0x408503983a64c828,
    0xc0acc0a00d0703dc,
    0xc0ad87420b6eb828,
    0xc0c4cb141f1b2332,
    0x409503983a64c82b,
    0x0000000000000000,
    0xbd68000000000000,
    0x0000000000000000,
    0xbd70000000000000,
    0x3d84000000000000,
    0xbd70000000000000,
    0x3db6800000000000,
    0xbd80000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0xc0b76cc531814afa,
    0x40b0e78cf8b366fc,
    0x40acc0a00d0703dc,
    0xc0c5ea2f7d2451f9,
    0xc0c4c44bd3ddd9b6,
    0x409503983a64c829,
];
const PORTAL_F: [u64; 36] = [
    0xc0acc0a00d0703dc,
    0x408503983a64c828,
    0x40b7733ace7eb588,
    0x409503983a64c82b,
    0xc0c4cb141f1b2332,
    0x40ad87420b6eb828,
    0x40acc0a00d0703dc,
    0xc08503983a64c828,
    0xc0b7733ace7eb588,
    0xc09503983a64c82b,
    0xc0bcc3882d45da36,
    0xc09b891fbf464410,
    0x40af398a63029400,
    0x408503983a64c826,
    0xc0acc0a00d0703dc,
    0xc09b891fbf464414,
    0x40bcc3882d45da36,
    0x409503983a64c824,
    0xc0af398a63029400,
    0xc08503983a64c826,
    0x40acc0a00d0703dc,
    0x409b891fbf464414,
    0x40bcbdb7ecc82d84,
    0x409503983a64c828,
    0x40acc0a00d0703dc,
    0xc0b0e78cf8b366fc,
    0x40b76cc531814afa,
    0x409503983a64c829,
    0xc0bcbdb7ecc82d83,
    0xc09b891fbf464420,
    0xc0acc0a00d0703dc,
    0x40b0e78cf8b366fc,
    0xc0b76cc531814afa,
    0xc09503983a64c829,
    0xc0c4c44bd3ddd9b6,
    0xc0c5ea2f7d2451f9,
];

fn phase134_cantilever() -> FrameAnalysisResult3D {
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(1.0, 0.0, 0.0).unwrap();
    model
        .add_member(n0, n1, phase134_section(), [0.0, 1.0, 0.0])
        .unwrap();
    model.fix_node(n0).unwrap();
    model
        .add_nodal_load(n1, 0.0, 1e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    model.solve().unwrap()
}

fn three_member_portal() -> FrameAnalysisResult3D {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.0, 3.0).unwrap();
    let c = m.add_node(4.0, 0.0, 3.0).unwrap();
    let d = m.add_node(4.0, 0.0, 0.0).unwrap();
    for (i, j) in [(a, b), (b, c), (c, d)] {
        m.add_member(i, j, phase134_section(), [0.0, 1.0, 0.0])
            .unwrap();
    }
    m.fix_node(a).unwrap();
    m.fix_node(d).unwrap();
    m.add_nodal_load(b, 1e4, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    m.add_nodal_load(c, 2e3, -5e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    m.solve().unwrap()
}

#[test]
fn frame_only_subset_is_still_bit_identical() {
    // (a) phase134 cantilever.
    let r = phase134_cantilever();
    assert_eq!(r.displacements.len(), 12);
    assert_eq!(bits(&r.displacements), CANT_U.to_vec(), "cantilever u");
    assert_eq!(bits(&r.reactions), CANT_R.to_vec(), "cantilever R");
    assert_eq!(
        bits(&r.member_end_forces.iter().flatten().copied().collect::<Vec<_>>()),
        CANT_F.to_vec(),
        "cantilever end forces"
    );

    // (b) three-member portal.
    let r = three_member_portal();
    assert_eq!(r.displacements.len(), 24);
    assert_eq!(bits(&r.displacements), PORTAL_U.to_vec(), "portal u");
    assert_eq!(bits(&r.reactions), PORTAL_R.to_vec(), "portal R");
    assert_eq!(
        bits(&r.member_end_forces.iter().flatten().copied().collect::<Vec<_>>()),
        PORTAL_F.to_vec(),
        "portal end forces"
    );
}

// ---------------------------------------------------------------------------
// Shared solid mesh builders
// ---------------------------------------------------------------------------

/// A `2 × 2 × 2` grid of nodes over `[0, 1]³`; node `idx[k][j][i] = k*9 + j*3 + i`.
fn grid_nodes(m: &mut FrameModel3D) {
    for k in 0..3 {
        for j in 0..3 {
            for i in 0..3 {
                assert_eq!(
                    m.add_node(i as f64 / 2.0, j as f64 / 2.0, k as f64 / 2.0)
                        .unwrap(),
                    k * 9 + j * 3 + i,
                    "node numbering must match"
                );
            }
        }
    }
}

/// The 8 node indices of grid cube `(k, j, i)`, in Hex8 node order.
fn hex_cube(k: usize, j: usize, i: usize) -> [usize; 8] {
    let at = |di: usize, dj: usize, dk: usize| (k + dk) * 9 + (j + dj) * 3 + (i + di);
    [
        at(0, 0, 0),
        at(1, 0, 0),
        at(1, 1, 0),
        at(0, 1, 0),
        at(0, 0, 1),
        at(1, 0, 1),
        at(1, 1, 1),
        at(0, 1, 1),
    ]
}

/// The five Tet4s of grid cube `(k, j, i)` (diagonal 0–6 decomposition, the
/// same pattern `SolidModel`'s unit-tet-cube uses).
fn tet_cube(k: usize, j: usize, i: usize) -> [[usize; 4]; 5] {
    let c = hex_cube(k, j, i);
    [
        [c[0], c[1], c[2], c[6]],
        [c[0], c[2], c[3], c[6]],
        [c[0], c[3], c[7], c[6]],
        [c[0], c[7], c[4], c[6]],
        [c[0], c[4], c[5], c[6]],
    ]
}

/// The standard support pattern used by `solid.rs`'s hex mesh test: `z = 0`
/// plane fixed in `z`, node 0 fully fixed, node 1 fixed in `y`.
fn apply_standard_supports_frame(m: &mut FrameModel3D) {
    for j in 0..3 {
        for i in 0..3 {
            m.fix_dof(j * 3 + i, Dof3D::Uz, 0.0).unwrap();
        }
    }
    m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
    m.fix_dof(0, Dof3D::Uz, 0.0).unwrap();
    m.fix_dof(1, Dof3D::Uy, 0.0).unwrap();
}

fn apply_standard_supports_solid(m: &mut SolidModel) {
    for j in 0..3 {
        for i in 0..3 {
            m.fix(j * 3 + i, [false, false, true]).unwrap();
        }
    }
    m.fix(0, [true, true, true]).unwrap();
    m.fix(1, [false, true, false]).unwrap();
}

// ---------------------------------------------------------------------------
// 2. Solids-only model == SolidModel
// ---------------------------------------------------------------------------

#[test]
fn solid_only_model_matches_solid_model() {
    // --- Hex8 block ------------------------------------------------------
    {
        let mut frame = FrameModel3D::new();
        let mut solid = SolidModel::new();
        grid_nodes(&mut frame);
        for k in 0..3 {
            for j in 0..3 {
                for i in 0..3 {
                    assert_eq!(
                        solid
                            .add_node(i as f64 / 2.0, j as f64 / 2.0, k as f64 / 2.0)
                            .unwrap(),
                        k * 9 + j * 3 + i
                    );
                }
            }
        }
        for k in 0..2 {
            for j in 0..2 {
                for i in 0..2 {
                    let nodes = hex_cube(k, j, i);
                    frame.add_solid_hex8(nodes, steel()).unwrap();
                    solid.add_hex8(nodes, steel()).unwrap();
                }
            }
        }
        apply_standard_supports_frame(&mut frame);
        apply_standard_supports_solid(&mut solid);
        frame
            .add_nodal_load(26, 100.0, -50.0, -30.0, 0.0, 0.0, 0.0)
            .unwrap();
        solid.nodal_load(26, 100.0, -50.0, -30.0).unwrap();

        let fr = frame.solve().unwrap();
        let sr = solid.solve().unwrap();
        compare_with_solid_model(&frame, &fr, &sr, "Hex8 block");
    }

    // --- Tet4 block ------------------------------------------------------
    {
        let mut frame = FrameModel3D::new();
        let mut solid = SolidModel::new();
        grid_nodes(&mut frame);
        for k in 0..3 {
            for j in 0..3 {
                for i in 0..3 {
                    assert_eq!(
                        solid
                            .add_node(i as f64 / 2.0, j as f64 / 2.0, k as f64 / 2.0)
                            .unwrap(),
                        k * 9 + j * 3 + i
                    );
                }
            }
        }
        for k in 0..2 {
            for j in 0..2 {
                for i in 0..2 {
                    for t in tet_cube(k, j, i) {
                        frame.add_solid_tet4(t, steel()).unwrap();
                        solid.add_tet4(t, steel()).unwrap();
                    }
                }
            }
        }
        apply_standard_supports_frame(&mut frame);
        apply_standard_supports_solid(&mut solid);
        frame
            .add_nodal_load(26, 100.0, -50.0, -30.0, 0.0, 0.0, 0.0)
            .unwrap();
        solid.nodal_load(26, 100.0, -50.0, -30.0).unwrap();

        let fr = frame.solve().unwrap();
        let sr = solid.solve().unwrap();
        compare_with_solid_model(&frame, &fr, &sr, "Tet4 block");
    }
}

/// Compare a solids-only `FrameModel3D` result against `SolidModel`:
/// displacements `1e-12` relative, reactions `1e-9` relative, stresses `1e-12`.
fn compare_with_solid_model(
    frame: &FrameModel3D,
    fr: &FrameAnalysisResult3D,
    sr: &structural_analysis::SolidAnalysisResult,
    label: &str,
) {
    let n = frame.n_nodes();
    assert_eq!(fr.displacements.len(), 6 * n);
    assert_eq!(sr.displacements.len(), n);

    let u_scale = sr
        .displacements
        .iter()
        .flatten()
        .fold(0.0_f64, |a, b| a.max(b.abs()));
    assert!(u_scale > 1e-12, "{label}: expected a non-trivial displacement");
    let mut du = 0.0_f64;
    for node in 0..n {
        for d in 0..3 {
            du = du.max((fr.displacements[6 * node + d] - sr.displacements[node][d]).abs());
        }
    }
    assert!(
        du <= 1e-12 * u_scale,
        "{label}: displacements max |Δ| = {du:.3e} > {:.3e}",
        1e-12 * u_scale
    );

    let r_scale = sr
        .reactions
        .iter()
        .flatten()
        .fold(0.0_f64, |a, b| a.max(b.abs()));
    assert!(r_scale > 1e-9, "{label}: expected a non-trivial reaction");
    let mut dr = 0.0_f64;
    for node in 0..n {
        for d in 0..3 {
            dr = dr.max((fr.reactions[6 * node + d] - sr.reactions[node][d]).abs());
        }
        // Rotational slots of translations-only nodes are exactly zero.
        for d in 3..6 {
            assert_eq!(fr.reactions[6 * node + d], 0.0, "{label}: phantom reaction");
        }
    }
    assert!(
        dr <= 1e-9 * r_scale,
        "{label}: reactions max |Δ| = {dr:.3e} > {:.3e}",
        1e-9 * r_scale
    );

    let got = frame.solid_stresses(fr).unwrap();
    assert_eq!(got.len(), sr.element_stresses.len(), "{label}: stress count");
    let mut scale = [0.0_f64; 6];
    for s in &sr.element_stresses {
        for st in &s.nodes {
            for (k, v) in [st.xx, st.yy, st.zz, st.xy, st.yz, st.zx].iter().enumerate() {
                scale[k] = scale[k].max(v.abs());
            }
        }
    }
    let mut worst = 0.0_f64;
    for (ei, (a, b)) in got.iter().zip(sr.element_stresses.iter()).enumerate() {
        for (ni, (sa, sb)) in a.nodes.iter().zip(b.nodes.iter()).enumerate() {
            for (k, (x, y)) in [
                (sa.xx, sb.xx),
                (sa.yy, sb.yy),
                (sa.zz, sb.zz),
                (sa.xy, sb.xy),
                (sa.yz, sb.yz),
                (sa.zx, sb.zx),
            ]
            .iter()
            .enumerate()
            {
                let err = (x - y).abs() / scale[k].max(1.0);
                worst = worst.max(err);
                assert!(
                    err <= 1e-12,
                    "{label}: element {ei} node {ni} component {k}: {x:.6e} vs {y:.6e}"
                );
            }
        }
    }
    println!("{label}: max relative stress discrepancy = {worst:.3e}");
}

// ---------------------------------------------------------------------------
// 3. Patch test in the global system
// ---------------------------------------------------------------------------

#[test]
fn solid_patch_test() {
    // A 2×2×2 Tet4 block with an exact linear displacement field
    // `u = (ε·x, 0, 0)` prescribed on every boundary node.  With ν = 0 the
    // stress state is uniaxial: σxx = E·ε, everything else zero.
    let e = 200.0e9;
    let eps = 1.0e-3;

    let mut m = FrameModel3D::new();
    grid_nodes(&mut m);
    for k in 0..2 {
        for j in 0..2 {
            for i in 0..2 {
                for t in tet_cube(k, j, i) {
                    m.add_solid_tet4(t, SolidMaterial::new(e, 0.0).unwrap())
                        .unwrap();
                }
            }
        }
    }

    let boundary = |i: usize, j: usize, k: usize| i == 0 || i == 2 || j == 0 || j == 2 || k == 0 || k == 2;
    for k in 0..3 {
        for j in 0..3 {
            for i in 0..3 {
                if !boundary(i, j, k) {
                    continue;
                }
                let node = k * 9 + j * 3 + i;
                m.fix_dof(node, Dof3D::Ux, eps * (i as f64 / 2.0)).unwrap();
                m.fix_dof(node, Dof3D::Uy, 0.0).unwrap();
                m.fix_dof(node, Dof3D::Uz, 0.0).unwrap();
            }
        }
    }

    let r = m.solve().unwrap();
    let interior = 1 * 9 + 1 * 3 + 1; // (0.5, 0.5, 0.5)

    // The interior node reproduces the linear field.
    let u_scale = eps;
    for d in 0..3 {
        let expected = if d == 0 { eps * 0.5 } else { 0.0 };
        let got = r.displacement(interior, Dof3D::ALL[d]).unwrap();
        assert!(
            (got - expected).abs() <= 1e-12 * u_scale,
            "interior u[{d}] = {got:.6e}, expected {expected:.6e}"
        );
    }

    // Constitutive stress: uniform σxx = E·ε over the block.
    let sigma_ref = e * eps;
    let stresses = m.solid_stresses(&r).unwrap();
    assert_eq!(stresses.len(), 40);
    for (ei, s) in stresses.iter().enumerate() {
        for (ni, st) in s.nodes.iter().enumerate() {
            let rel = (st.xx - sigma_ref).abs() / sigma_ref;
            assert!(
                rel <= 1e-6,
                "element {ei} node {ni}: σxx {:.6e} vs {sigma_ref:.6e} (rel {rel:.3e})",
                st.xx
            );
            assert!(
                st.yy.abs() <= 1e-6 * sigma_ref && st.zz.abs() <= 1e-6 * sigma_ref,
                "element {ei} node {ni}: σyy {:.3e}, σzz {:.3e} (expected 0)",
                st.yy,
                st.zz
            );
            assert!(
                st.xy.abs() <= 1e-6 * sigma_ref
                    && st.yz.abs() <= 1e-6 * sigma_ref
                    && st.zx.abs() <= 1e-6 * sigma_ref,
                "element {ei} node {ni}: unexpected shear"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Equilibrium of the assembled system (nodal load + solid body load)
// ---------------------------------------------------------------------------

#[test]
fn reaction_equals_applied_load_solid() {
    let mut m = FrameModel3D::new();
    grid_nodes(&mut m);
    for k in 0..2 {
        for j in 0..2 {
            for i in 0..2 {
                m.add_solid_hex8(hex_cube(k, j, i), steel()).unwrap();
            }
        }
    }
    apply_standard_supports_frame(&mut m);

    // A nodal load at the far corner ...
    let node = 26;
    let f = [100.0, -50.0, -30.0];
    m.add_nodal_load(node, f[0], f[1], f[2], 0.0, 0.0, 0.0)
        .unwrap();

    // ... and a uniform body load (self-weight-like) on element 0.
    let dir = [0.0, 0.0, -1.0];
    let mag = 7850.0 * 9.81;
    m.add_solid_load(0, dir, mag).unwrap();

    let r = m.solve().unwrap();

    let coords = |n: usize| {
        let p = m.node(n).unwrap();
        [p.x(), p.y(), p.z()]
    };
    let centre = coords(node);

    // The solid load's resultant: magnitude · V · direction at the centroid of
    // element 0 (the cube [0, 0.5]³, V = 0.125, centroid (0.25, 0.25, 0.25)).
    let vol = 0.125;
    let f_solid = [mag * dir[0] * vol, mag * dir[1] * vol, mag * dir[2] * vol];
    let centroid = [0.25, 0.25, 0.25];

    // ΣR + ΣF = 0
    let mut sum_r = [0.0_f64; 3];
    for n in 0..m.n_nodes() {
        for d in 0..3 {
            sum_r[d] += r.reactions[6 * n + d];
        }
    }
    let f_total = [
        f[0] + f_solid[0],
        f[1] + f_solid[1],
        f[2] + f_solid[2],
    ];
    let f_norm = f_total.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
    for d in 0..3 {
        let residual = sum_r[d] + f_total[d];
        assert!(
            residual.abs() <= 1e-9 * f_norm.max(1.0),
            "force equilibrium component {d}: |ΣR+ΣF| = {residual:.3e}"
        );
    }

    // Σ(r×R) + Σ(r×F) = 0, with the solid load applied at its centroid.
    let mut sum_m = [0.0_f64; 3];
    for n in 0..m.n_nodes() {
        let p = coords(n);
        let rf = [r.reactions[6 * n], r.reactions[6 * n + 1], r.reactions[6 * n + 2]];
        sum_m[0] += p[1] * rf[2] - p[2] * rf[1];
        sum_m[1] += p[2] * rf[0] - p[0] * rf[2];
        sum_m[2] += p[0] * rf[1] - p[1] * rf[0];
    }
    let cross = |p: [f64; 3], q: [f64; 3]| {
        [
            p[1] * q[2] - p[2] * q[1],
            p[2] * q[0] - p[0] * q[2],
            p[0] * q[1] - p[1] * q[0],
        ]
    };
    let cf = cross(centre, f);
    let cs = cross(centroid, f_solid);
    let m_scale = (0..3)
        .map(|d| cf[d].abs().max(cs[d].abs()))
        .fold(0.0_f64, |a, b| a.max(b));
    for d in 0..3 {
        let residual = sum_m[d] + cf[d] + cs[d];
        assert!(
            residual.abs() <= 1e-9 * m_scale.max(1.0),
            "moment equilibrium component {d}: |ΣM+ΣM_F| = {residual:.3e} (scale {m_scale:.3e})"
        );
    }
}

// ---------------------------------------------------------------------------
// 5. Member/solid continuity at a shared node
// ---------------------------------------------------------------------------

#[test]
fn frame_solid_shared_node_continuity() {
    // A single Tet4 (soft material) with nodes A, B, C fixed and node S free;
    // a steel member runs from S up to the free tip T, which carries the load.
    // The member is added **before** the solid, so S is a 6-DOF node shared by
    // both elements (see the DOF-conflict rule for the opposite order).
    let mut m = FrameModel3D::new();
    let s = m.add_node(0.0, 0.0, 0.0).unwrap(); // node 0 — shared
    let a = m.add_node(0.1, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.1, 0.0).unwrap();
    let c = m.add_node(0.0, 0.0, 0.1).unwrap();
    let t = m.add_node(0.0, 0.0, 1.0).unwrap(); // node 4 — member tip

    // A stocky steel member: flexible enough that the soft solid carries a
    // comparable share of the strain energy.
    let section = FrameSection3D::new(200e9, 80e9, 1e-4, 1e-7, 1e-7, 1e-7).unwrap();
    m.add_member(s, t, section, [0.0, 1.0, 0.0]).unwrap();
    m.add_solid_tet4([s, a, b, c], soft_solid()).unwrap();

    for n in [a, b, c] {
        m.pin_node(n).unwrap();
    }
    // The member's tip is free, so the shared node's rotations must be held:
    // the solid couples translations only, and a free-ended member leaves the
    // rigid rotation about S unrestrained (a singular system).
    for d in [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz] {
        m.fix_dof(s, d, 0.0).unwrap();
    }
    let F = 1.0e3;
    m.add_nodal_load(t, F, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    assert_eq!(m.n_solids(), 1);

    // The shared node carries 6 DOFs, the solid-only nodes 3.
    let map = m.dof_map();
    assert!(map.is_compacted());
    assert_eq!(map.node_dof_count(s), 6);
    for n in [a, b, c] {
        assert_eq!(map.node_dof_count(n), 3);
    }

    // --- work identity `2U = fᵀu` over the global element blocks ----------
    let elem = m.solid(0).unwrap();
    let coords: Vec<[f64; 3]> = elem
        .nodes()
        .iter()
        .map(|&n| {
            let p = m.node(n).unwrap();
            [p.x(), p.y(), p.z()]
        })
        .collect();
    let (k_solid, dim) = solid_element_global_stiffness(&elem, &coords).unwrap();
    assert_eq!(dim, 12);
    let mut u_solid = [0.0_f64; 12];
    for (i, &n) in elem.nodes().iter().enumerate() {
        for d in 0..3 {
            u_solid[3 * i + d] = r.displacements[6 * n + d];
        }
    }
    let mut two_u_solid = 0.0_f64;
    for i in 0..12 {
        for j in 0..12 {
            two_u_solid += u_solid[i] * k_solid[i * 12 + j] * u_solid[j];
        }
    }

    let member = m.member(0).unwrap();
    let km = member
        .global_stiffness(
            {
                let p = m.node(member.node_i()).unwrap();
                (p.x(), p.y(), p.z())
            },
            {
                let p = m.node(member.node_j()).unwrap();
                (p.x(), p.y(), p.z())
            },
        )
        .unwrap();
    let mut u_member = [0.0_f64; 12];
    for d in 0..6 {
        u_member[d] = r.displacements[6 * s + d];
        u_member[6 + d] = r.displacements[6 * t + d];
    }
    let mut two_u_member = 0.0_f64;
    for i in 0..12 {
        for j in 0..12 {
            two_u_member += u_member[i] * km[i][j] * u_member[j];
        }
    }

    let two_u = two_u_solid + two_u_member;
    let f_dot_u = F * r.displacements[6 * t];
    let work_res = (two_u - f_dot_u).abs();
    let work_scale = two_u.abs().max(f_dot_u.abs());
    assert!(
        work_res <= 1e-10 * work_scale,
        "work identity: |2U − fᵀu| = {work_res:.3e} (2U = {two_u:.6e}, fᵀu = {f_dot_u:.6e})"
    );

    let solid_share = two_u_solid.abs() / (two_u_solid.abs() + two_u_member.abs());
    println!(
        "strain energy split: solid {:.2}% / member {:.2}% (2U_solid = {two_u_solid:.6e}, \
         2U_member = {two_u_member:.6e})",
        100.0 * solid_share,
        100.0 * (1.0 - solid_share)
    );
    assert!(
        solid_share > 0.05 && solid_share < 0.95,
        "load must genuinely split, got {:.2}% in the solid",
        100.0 * solid_share
    );

    // The load really reaches the solid through the shared node: the member's
    // base force and the solid's nodal force at S cancel (S is unloaded).
    let mut member_force_at_s = [0.0_f64; 3];
    for i in 0..3 {
        for j in 0..12 {
            member_force_at_s[i] += km[i][j] * u_member[j];
        }
    }
    let mut solid_force_at_s = [0.0_f64; 3];
    for i in 0..3 {
        for j in 0..12 {
            solid_force_at_s[i] += k_solid[i * 12 + j] * u_solid[j];
        }
    }
    for d in 0..3 {
        let sum = member_force_at_s[d] + solid_force_at_s[d];
        assert!(
            sum.abs() <= 1e-9 * F,
            "node S equilibrium component {d}: {sum:.3e}"
        );
    }

    // --- rigid-body variant ----------------------------------------------
    // Every DOF prescribed to a rigid motion: translations everywhere,
    // rotations at the 6-DOF nodes (S and T); the solid-only nodes have no
    // rotational DOFs.
    let mut m = FrameModel3D::new();
    let s = m.add_node(0.0, 0.0, 0.0).unwrap();
    let a = m.add_node(0.1, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.1, 0.0).unwrap();
    let c = m.add_node(0.0, 0.0, 0.1).unwrap();
    let t = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_member(s, t, section, [0.0, 1.0, 0.0]).unwrap();
    m.add_solid_tet4([s, a, b, c], soft_solid()).unwrap();

    let trans = [1.0, -2.0, 0.5];
    let theta = [3.0e-4, -2.0e-4, 1.5e-4];
    let rigid = |p: [f64; 3]| {
        [
            trans[0] + theta[1] * p[2] - theta[2] * p[1],
            trans[1] + theta[2] * p[0] - theta[0] * p[2],
            trans[2] + theta[0] * p[1] - theta[1] * p[0],
        ]
    };
    let mut max_u = 0.0_f64;
    for n in 0..m.n_nodes() {
        let p = {
            let p = m.node(n).unwrap();
            [p.x(), p.y(), p.z()]
        };
        let u = rigid(p);
        max_u = max_u.max(u[0].abs().max(u[1].abs()).max(u[2].abs()));
        for d in 0..3 {
            m.fix_dof(n, Dof3D::ALL[d], u[d]).unwrap();
        }
        if m.node_dof_set(n) == Some(NodeDofSet::Full) {
            for d in 0..3 {
                m.fix_dof(n, Dof3D::ALL[3 + d], theta[d]).unwrap();
            }
        }
    }

    // max(diag K), summed exactly as the assembly does (through the DofMap).
    let map = m.dof_map();
    let mut diag = vec![0.0; map.n_global()];
    let elem = m.solid(0).unwrap();
    let coords: Vec<[f64; 3]> = elem
        .nodes()
        .iter()
        .map(|&n| {
            let p = m.node(n).unwrap();
            [p.x(), p.y(), p.z()]
        })
        .collect();
    let (k_solid, _) = solid_element_global_stiffness(&elem, &coords).unwrap();
    for (i, &n) in elem.nodes().iter().enumerate() {
        for d in 0..3 {
            let g = map.index(n, d);
            diag[g] += k_solid[(3 * i + d) * 12 + 3 * i + d];
        }
    }
    let member = m.member(0).unwrap();
    let km = member
        .global_stiffness(
            {
                let p = m.node(member.node_i()).unwrap();
                (p.x(), p.y(), p.z())
            },
            {
                let p = m.node(member.node_j()).unwrap();
                (p.x(), p.y(), p.z())
            },
        )
        .unwrap();
    for (i, n) in [member.node_i(), member.node_j()].into_iter().enumerate() {
        for d in 0..6 {
            let g = map.index(n, d);
            diag[g] += km[6 * i + d][6 * i + d];
        }
    }
    let max_diag = diag.iter().fold(0.0_f64, |a, b| a.max(b.abs()));

    let r = m.solve().unwrap();
    let max_r = max_abs(&r.reactions);
    let bound = 1e-9 * max_diag * max_u;
    assert!(
        max_r <= bound,
        "rigid motion: max|R| = {max_r:.3e} > {bound:.3e} (max diag K {max_diag:.3e})"
    );
    let vm = m
        .solid_stresses(&r)
        .unwrap()
        .iter()
        .fold(0.0_f64, |a, s| a.max(s.max_von_mises()));
    assert!(vm < 1.0, "rigid motion: von Mises {vm:.3e} Pa");
}

// ---------------------------------------------------------------------------
// 6. DofMap identity / determinism
// ---------------------------------------------------------------------------

#[test]
fn mixed_dof_numbering_is_the_identity_without_solids() {
    // --- frame + shell model: the map is exactly 6n+d --------------------
    let mut m = FrameModel3D::new();
    for j in 0..3 {
        for i in 0..3 {
            m.add_node(i as f64, j as f64, 0.0).unwrap();
        }
    }
    for j in 0..2 {
        for i in 0..2 {
            m.add_shell_quad4(
                [j * 3 + i, j * 3 + i + 1, (j + 1) * 3 + i + 1, (j + 1) * 3 + i],
                structural_analysis::ShellMaterial::new(200e9, 0.3).unwrap(),
                0.05,
            )
            .unwrap();
        }
    }
    let map = m.dof_map();
    assert!(!map.is_compacted(), "no solids ⇒ no compaction");
    assert!(map.is_identity());
    assert_eq!(map.n_global(), 6 * m.n_nodes());
    for n in 0..m.n_nodes() {
        assert_eq!(map.node_dof_count(n), 6);
        assert_eq!(m.node_dof_set(n), Some(NodeDofSet::Full));
        for d in 0..6 {
            assert_eq!(map.index(n, d), 6 * n + d, "identity map must be 6n+d");
            assert!(map.has_dof(n, d));
        }
    }
    // Two calls on the same model return equal maps.
    assert_eq!(m.dof_map(), map);

    // --- solid model: deterministic compaction across runs ---------------
    let build = || {
        let mut m = FrameModel3D::new();
        grid_nodes(&mut m);
        for k in 0..2 {
            for j in 0..2 {
                for i in 0..2 {
                    for t in tet_cube(k, j, i) {
                        m.add_solid_tet4(t, steel()).unwrap();
                    }
                }
            }
        }
        m
    };
    let m1 = build();
    let m2 = build();
    let (map1, map2) = (m1.dof_map(), m2.dof_map());
    assert!(map1.is_compacted());
    assert_eq!(map1, map2, "the compacted numbering must be deterministic");
    assert_eq!(map1.n_global(), 3 * m1.n_nodes());
    // Every node is translations-only here, so the compacted numbering is
    // exactly `3n+d` — the 3-DOF identity.
    for n in 0..m1.n_nodes() {
        assert_eq!(map1.node_dof_count(n), 3);
        for d in 0..3 {
            assert_eq!(map1.index(n, d), 3 * n + d);
        }
        assert!(!map1.has_dof(n, 3));
    }
    // The numbering is gapless: every system index is used exactly once.
    let mut seen: Vec<usize> = Vec::new();
    for n in 0..map1.n_nodes() {
        for d in 0..map1.node_dof_count(n) {
            seen.push(map1.index(n, d));
        }
    }
    seen.sort_unstable();
    assert_eq!(seen, (0..map1.n_global()).collect::<Vec<_>>());

    // --- mixed model: the documented layout -------------------------------
    // Member first (node 0 becomes 6-DOF), then the Tet4 sharing node 0.
    let mut m = FrameModel3D::new();
    let s = m.add_node(0.0, 0.0, 0.0).unwrap();
    let a = m.add_node(0.1, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.1, 0.0).unwrap();
    let c = m.add_node(0.0, 0.0, 0.1).unwrap();
    let t = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_member(s, t, phase134_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.add_solid_tet4([s, a, b, c], steel()).unwrap();
    let map = m.dof_map();
    assert!(map.is_compacted());
    // node 0 (6 DOF): 0..5 — nodes 1..3 (3 DOF each): 6..8, 9..11, 12..14 —
    // node 4 (6 DOF): 15..20.
    assert_eq!(map.index(0, 5), 5);
    assert_eq!(map.index(1, 0), 6);
    assert_eq!(map.index(1, 2), 8);
    assert_eq!(map.index(2, 2), 11);
    assert_eq!(map.index(3, 2), 14);
    assert_eq!(map.index(4, 0), 15);
    assert_eq!(map.index(4, 5), 20);
    assert_eq!(map.n_global(), 21);
    // And the reverse lookup agrees.
    for n in 0..map.n_nodes() {
        for d in 0..map.node_dof_count(n) {
            assert_eq!(map.owner(map.index(n, d)), (n, d));
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Solid loads flow through prepared cases
// ---------------------------------------------------------------------------

#[test]
fn solid_load_flows_through_prepared_cases() {
    use structural_analysis::FrameLoadCase3D;

    let mut m = FrameModel3D::new();
    grid_nodes(&mut m);
    for k in 0..2 {
        for j in 0..2 {
            for i in 0..2 {
                m.add_solid_hex8(hex_cube(k, j, i), steel()).unwrap();
            }
        }
    }
    apply_standard_supports_frame(&mut m);

    let dir = [0.0, 0.0, -1.0];
    let mag = 7850.0 * 9.81;

    // Direct solve with the loads on the model.
    m.add_nodal_load(26, 100.0, -50.0, -30.0, 0.0, 0.0, 0.0)
        .unwrap();
    m.add_solid_load(0, dir, mag).unwrap();
    m.add_solid_load(7, [1.0, 0.0, 0.0], 2.0 * mag).unwrap();
    let direct = m.solve().unwrap();

    // Prepared solve with the same loads in a case.
    let mut model = FrameModel3D::new();
    grid_nodes(&mut model);
    for k in 0..2 {
        for j in 0..2 {
            for i in 0..2 {
                model.add_solid_hex8(hex_cube(k, j, i), steel()).unwrap();
            }
        }
    }
    apply_standard_supports_frame(&mut model);
    let mut case = FrameLoadCase3D::new("self-weight + point");
    case.add_nodal_load(26, 2, -30.0).unwrap();
    case.add_nodal_load(26, 0, 100.0).unwrap();
    case.add_nodal_load(26, 1, -50.0).unwrap();
    case.add_solid_load(FrameSolidLoad {
        element: 0,
        direction: dir,
        magnitude: mag,
    })
    .unwrap();
    case.add_solid_load(FrameSolidLoad {
        element: 7,
        direction: [1.0, 0.0, 0.0],
        magnitude: 2.0 * mag,
    })
    .unwrap();
    let prepared = model.prepare().unwrap();
    let got = prepared.solve_case(&case).unwrap();

    let u_scale = max_abs(&direct.displacements).max(1.0);
    let mut du = 0.0_f64;
    for (a, b) in direct.displacements.iter().zip(got.result.displacements.iter()) {
        du = du.max((a - b).abs());
    }
    assert!(
        du <= 1e-10 * u_scale,
        "prepared vs direct displacements: {du:.3e} > {:.3e}",
        1e-10 * u_scale
    );
    let r_scale = max_abs(&direct.reactions).max(1.0);
    let mut dr = 0.0_f64;
    for (a, b) in direct.reactions.iter().zip(got.result.reactions.iter()) {
        dr = dr.max((a - b).abs());
    }
    assert!(
        dr <= 1e-10 * r_scale,
        "prepared vs direct reactions: {dr:.3e} > {:.3e}",
        1e-10 * r_scale
    );

    // A combination of two cases agrees with the single merged case.
    let mut c1 = FrameLoadCase3D::new("point");
    c1.add_nodal_load(26, 2, -30.0).unwrap();
    c1.add_nodal_load(26, 0, 100.0).unwrap();
    c1.add_nodal_load(26, 1, -50.0).unwrap();
    let mut c2 = FrameLoadCase3D::new("weight");
    c2.add_solid_load(FrameSolidLoad {
        element: 0,
        direction: dir,
        magnitude: mag,
    })
    .unwrap();
    c2.add_solid_load(FrameSolidLoad {
        element: 7,
        direction: [1.0, 0.0, 0.0],
        magnitude: 2.0 * mag,
    })
    .unwrap();
    let mut combo = structural_analysis::FrameLoadCombination3D::new("all");
    combo.add_term(0, 1.0).unwrap();
    combo.add_term(1, 1.0).unwrap();
    let comb = prepared.solve_combination(&combo, &[c1, c2]).unwrap();
    let mut dc = 0.0_f64;
    for (a, b) in got
        .result
        .displacements
        .iter()
        .zip(comb.result.displacements.iter())
    {
        dc = dc.max((a - b).abs());
    }
    assert!(dc <= 1e-10 * u_scale, "combination vs merged case: {dc:.3e}");
}

// ---------------------------------------------------------------------------
// 8. Modal / buckling refuse models with solids
// ---------------------------------------------------------------------------

#[test]
fn modal_and_buckling_refuse_solids() {
    // A frame member plus a solid element (the static solve works).
    let mut m = FrameModel3D::new();
    let s = m.add_node(0.0, 0.0, 0.0).unwrap();
    let t = m.add_node(0.0, 0.0, 1.0).unwrap();
    let n2 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n3 = m.add_node(0.0, 1.0, 0.0).unwrap();
    m.add_member(s, t, phase134_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(t).unwrap();
    m.add_solid_tet4(
        [s, t, n2, n3],
        steel(),
    )
    .unwrap();
    // The member axis runs through S and T, so the tet's two remaining nodes
    // would spin about it unrestrained: hold them.
    m.pin_node(n2).unwrap();
    m.pin_node(n3).unwrap();
    m.add_nodal_load(t, 0.0, 0.0, -1e3, 0.0, 0.0, 0.0).unwrap();
    assert_eq!(m.n_solids(), 1);

    let err = m.modal(2).unwrap_err();
    match &err {
        FemError::InvalidModel(msg) => {
            assert!(msg.contains("solid"), "modal error must name solids: {msg}");
            assert!(msg.contains("mass"), "modal error must say why: {msg}");
        }
        other => panic!("modal: unexpected error {other:?}"),
    }
    println!("modal error: {err}");

    let err = m.buckling(2).unwrap_err();
    match &err {
        FemError::InvalidModel(msg) => {
            assert!(
                msg.contains("solid"),
                "buckling error must name solids: {msg}"
            );
            assert!(
                msg.contains("geometric stiffness"),
                "buckling error must say why: {msg}"
            );
        }
        other => panic!("buckling: unexpected error {other:?}"),
    }
    println!("buckling error: {err}");

    // The static solve is unaffected.
    assert!(m.solve().is_ok());
}

// ---------------------------------------------------------------------------
// 9. Validation: geometry and DOF conflicts
// ---------------------------------------------------------------------------

#[test]
fn solid_validation_rejects_bad_geometry_and_dof_conflicts() {
    let mat = steel();

    // --- inverted Tet4 ----------------------------------------------------
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(1.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(0.0, 1.0, 0.0).unwrap();
    let n3 = m.add_node(0.0, 0.0, 1.0).unwrap();
    // Swapping two nodes reverses the orientation → negative volume.
    let err = m.add_solid_tet4([n0, n2, n1, n3], mat).unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("volume"), "inverted Tet4 must be rejected: {msg}");
    // The same element with a valid order is accepted.
    assert!(m.add_solid_tet4([n0, n1, n2, n3], mat).is_ok());

    // --- Hex8 with a duplicated node --------------------------------------
    let mut h = FrameModel3D::new();
    let ids: Vec<usize> = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
    .iter()
    .map(|&[x, y, z]| h.add_node(x, y, z).unwrap())
    .collect();
    let err = h
        .add_solid_hex8([ids[0], ids[1], ids[2], ids[2], ids[4], ids[5], ids[6], ids[7]], mat)
        .unwrap_err();
    assert!(
        err.to_string().contains("repeated node"),
        "duplicated Hex8 node must be rejected: {err}"
    );

    // --- out-of-range node ------------------------------------------------
    let mut o = FrameModel3D::new();
    o.add_node(0.0, 0.0, 0.0).unwrap();
    assert!(o.add_solid_tet4([0, 1, 2, 3], mat).is_err());

    // --- DOF conflict: solid node + frame member --------------------------
    // The solid is added first, so its nodes are translations-only; a frame
    // member framing into one of them would silently lose its rotational
    // coupling and is refused.
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], mat).unwrap();
    let e = m.add_node(0.0, 0.0, 1.0).unwrap();
    let err = m.add_member(a, e, phase134_section(), [0.0, 1.0, 0.0]).unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("DOF conflict"), "error must name the conflict: {msg}");
    assert!(msg.contains("node 0"), "error must name the node: {msg}");
    assert!(
        msg.contains("rotational coupling"),
        "error must explain the loss: {msg}"
    );
    println!("DOF-conflict error: {err}");

    // A shell on the same node is refused for the same reason.
    let mut sh = FrameModel3D::new();
    for j in 0..3 {
        for i in 0..3 {
            sh.add_node(i as f64, j as f64, 0.0).unwrap();
        }
    }
    let p = sh.add_node(0.5, 0.5, 1.0).unwrap();
    sh.add_solid_tet4([0, 1, 4, p], mat).unwrap();
    let err = sh
        .add_shell_quad4(
            [0, 1, 5, 4],
            structural_analysis::ShellMaterial::new(200e9, 0.3).unwrap(),
            0.05,
        )
        .unwrap_err();
    assert!(
        err.to_string().contains("DOF conflict"),
        "shell on a solid node must be refused: {err}"
    );

    // --- loads / constraints on non-existent DOFs -------------------------
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], mat).unwrap();
    // A moment needs a rotational DOF the node does not carry.
    let err = m.add_nodal_load(a, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0).unwrap_err();
    assert!(
        err.to_string().contains("rotation"),
        "moment on a solid node must be refused: {err}"
    );
    // A force is fine.
    assert!(m.add_nodal_load(a, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0).is_ok());
    // A rotational restraint is not.
    assert!(m.fix_dof(a, Dof3D::Rx, 0.0).is_err());
    assert!(m.add_ground_spring(a, 4, 1.0e3).is_err());
    assert!(m.add_ground_spring(a, 1, 1.0e3).is_ok());

    // --- solid load validation --------------------------------------------
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], mat).unwrap();
    assert!(m.add_solid_load(0, [0.0, 0.0, 0.0], 1.0).is_err()); // zero direction
    assert!(m.add_solid_load(0, [0.0, 0.0, -1.0], f64::NAN).is_err());
    assert!(m.add_solid_load(0, [f64::NAN, 0.0, 0.0], 1.0).is_err());
    assert!(m.add_solid_load(1, [0.0, 0.0, -1.0], 1.0).is_err()); // out of bounds
    m.add_solid_load(0, [0.0, 0.0, -2.0], 100.0).unwrap();
    // The direction is unit-normalised on add.
    let load = m.solid_loads()[0];
    let n = (load.direction[0].powi(2) + load.direction[1].powi(2) + load.direction[2].powi(2)).sqrt();
    assert!((n - 1.0).abs() <= 1e-15, "direction must be unit, got norm {n}");
}

// ---------------------------------------------------------------------------
// Extra gates
// ---------------------------------------------------------------------------

/// The opposite claim order works: the member is added **first**, so the
/// shared node is 6-DOF when the solid arrives, and the solid scatters into
/// the translational subset.
#[test]
fn member_before_solid_shares_the_node() {
    let mut m = FrameModel3D::new();
    let s = m.add_node(0.0, 0.0, 0.0).unwrap();
    let a = m.add_node(0.1, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.1, 0.0).unwrap();
    let c = m.add_node(0.0, 0.0, 0.1).unwrap();
    let t = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_member(s, t, phase134_section(), [0.0, 1.0, 0.0])
        .unwrap();
    m.add_solid_tet4([s, a, b, c], steel()).unwrap();
    for n in [a, b, c] {
        m.pin_node(n).unwrap();
    }
    m.fix_node(t).unwrap();
    m.add_nodal_load(s, 1.0e3, -500.0, 250.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();

    assert_eq!(m.node_dof_set(s), Some(NodeDofSet::Full));
    for n in [a, b, c] {
        assert_eq!(m.node_dof_set(n), Some(NodeDofSet::TranslationsOnly));
    }
    // Finite everywhere, and the load reaches both elements.
    assert!(r.displacements.iter().all(|v| v.is_finite()));
    assert!(r.reactions.iter().all(|v| v.is_finite()));
    let elem = m.solid(0).unwrap();
    let coords: Vec<[f64; 3]> = elem
        .nodes()
        .iter()
        .map(|&n| {
            let p = m.node(n).unwrap();
            [p.x(), p.y(), p.z()]
        })
        .collect();
    let (k, dim) = solid_element_global_stiffness(&elem, &coords).unwrap();
    let mut u = [0.0_f64; 12];
    for (i, &n) in elem.nodes().iter().enumerate() {
        for d in 0..3 {
            u[3 * i + d] = r.displacements[6 * n + d];
        }
    }
    let mut two_u = 0.0_f64;
    for i in 0..dim {
        for j in 0..dim {
            two_u += u[i] * k[i * dim + j] * u[j];
        }
    }
    assert!(two_u > 0.0, "the solid must carry strain energy");
    let stresses = m.solid_stresses(&r).unwrap();
    assert!(stresses[0].max_von_mises() > 0.0);
}

/// The singularity rule: a solid bolted to a frame node that no member frames
/// into leaves the node's rotations unrestrained, and the solve says so
/// instead of failing cryptically or returning NaN.
///
/// The message contract changed when the element-list heuristic
/// (`validate_rotational_restraint`) was replaced by a real pivot scan: it now
/// names the offending DOF as `rotation about X (rx)` instead of speaking about
/// "rotational DOFs" in general. The substance — rejection, node and rotation
/// named, "singular" stated — is unchanged.
#[test]
fn solid_node_with_unrestrained_rotations_is_rejected() {
    let mat = steel();
    // (a) A spring ("bolt") from a solid node to a free node: the node becomes
    // 6-DOF, but nothing holds its rotations.
    {
        let mut m = FrameModel3D::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(0.1, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 0.1, 0.0).unwrap();
        let d = m.add_node(0.0, 0.0, 0.1).unwrap();
        m.add_solid_tet4([a, b, c, d], mat).unwrap();
        for n in [b, c, d] {
            m.pin_node(n).unwrap();
        }
        let q = m.add_node(0.0, 0.0, 1.0).unwrap();
        m.add_spring(a, q, structural_analysis::SpringStiffness::axial(1.0e5), [0.0, 1.0, 0.0])
            .unwrap();
        m.add_nodal_load(a, 1.0e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
        let err = m.solve().unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("rotation about") && msg.contains("node 0") && msg.contains("singular"),
            "unrestrained rotations must be reported by node and DOF: {msg}"
        );
        println!("singularity error (spring bolt): {err}");
    }
    // (b) The same bolt, but the far node is held by a fixed support: the
    // rotations are restrained through the spring and the model solves.
    {
        let mut m = FrameModel3D::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(0.1, 0.0, 0.0).unwrap();
        let c = m.add_node(0.0, 0.1, 0.0).unwrap();
        let d = m.add_node(0.0, 0.0, 0.1).unwrap();
        m.add_solid_tet4([a, b, c, d], mat).unwrap();
        for n in [b, c, d] {
            m.pin_node(n).unwrap();
        }
        let q = m.add_node(0.0, 0.0, 1.0).unwrap();
        let stiff = structural_analysis::SpringStiffness {
            axial: 1.0e5,
            shear_y: 1.0e5,
            shear_z: 1.0e5,
            torsion: 1.0e5,
            bending_y: 1.0e5,
            bending_z: 1.0e5,
        };
        m.add_spring(a, q, stiff, [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(q).unwrap();
        m.add_nodal_load(a, 1.0e3, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
        let r = m.solve().unwrap();
        assert!(r.displacements.iter().all(|v| v.is_finite()));
        assert!(r.reactions.iter().all(|v| v.is_finite()));
    }
}

/// A free DOF with no stiffness at all is reported by name (the algebraic
/// singularity guard).
#[test]
fn dof_with_no_stiffness_is_reported() {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], steel()).unwrap();
    // Fix the solid, then add an isolated node with nothing attached.
    for n in [a, b, c, d] {
        m.pin_node(n).unwrap();
    }
    let stray = m.add_node(5.0, 5.0, 5.0).unwrap();
    m.add_nodal_load(stray, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    let err = m.solve().unwrap_err();
    let msg = err.to_string();
    assert!(
        msg.contains("no stiffness") && msg.contains("node 4"),
        "the empty row must be reported by name: {msg}"
    );
    println!("zero-row error: {err}");
}

/// `solid_stresses` refuses a result from a different model.
#[test]
fn solid_stresses_rejects_foreign_result() {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.1, 0.0, 0.0).unwrap();
    let c = m.add_node(0.0, 0.1, 0.0).unwrap();
    let d = m.add_node(0.0, 0.0, 0.1).unwrap();
    m.add_solid_tet4([a, b, c, d], steel()).unwrap();
    for n in [a, b, c, d] {
        m.pin_node(n).unwrap();
    }
    let r = m.solve().unwrap();

    // A frame-only model's result has a different node count / DOF count.
    let mut o = FrameModel3D::new();
    let x = o.add_node(0.0, 0.0, 0.0).unwrap();
    let y = o.add_node(1.0, 0.0, 0.0).unwrap();
    o.add_member(x, y, phase134_section(), [0.0, 1.0, 0.0]).unwrap();
    o.fix_node(x).unwrap();
    o.add_nodal_load(y, 0.0, -1e3, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r2 = o.solve().unwrap();
    assert!(m.solid_stresses(&r2).is_err());
    assert!(m.solid_stresses(&r).is_ok());
}

/// The body-load formula: the consistent nodal loads of a uniform body load
/// are statically equivalent to `magnitude · V · direction` at the centroid.
#[test]
fn solid_body_load_resultant_is_the_volume_times_direction() {
    let mut m = FrameModel3D::new();
    grid_nodes(&mut m);
    for k in 0..2 {
        for j in 0..2 {
            for i in 0..2 {
                m.add_solid_hex8(hex_cube(k, j, i), steel()).unwrap();
            }
        }
    }
    let dir = {
        let d: [f64; 3] = [1.0, 2.0, -0.5];
        let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        [d[0] / n, d[1] / n, d[2] / n]
    };
    let mag = 1234.5;
    m.add_solid_load(0, dir, mag).unwrap();
    let load = m.solid_loads()[0];

    let elem = m.solid(0).unwrap();
    let coords: Vec<[f64; 3]> = elem
        .nodes()
        .iter()
        .map(|&n| {
            let p = m.node(n).unwrap();
            [p.x(), p.y(), p.z()]
        })
        .collect();
    let f = solid_element_body_load(&elem, &coords, load.direction, load.magnitude).unwrap();
    assert_eq!(f.len(), 24);

    // Element 0 is the cube [0, 0.5]³: V = 0.125, centroid (0.25, 0.25, 0.25).
    let vol = 0.125;
    let centroid = [0.25, 0.25, 0.25];
    let mut sum = [0.0_f64; 3];
    let mut moment = [0.0_f64; 3];
    for (i, p) in coords.iter().enumerate() {
        for k in 0..3 {
            sum[k] += f[3 * i + k];
        }
        moment[0] += p[1] * f[3 * i + 2] - p[2] * f[3 * i + 1];
        moment[1] += p[2] * f[3 * i + 0] - p[0] * f[3 * i + 2];
        moment[2] += p[0] * f[3 * i + 1] - p[1] * f[3 * i + 0];
    }
    for k in 0..3 {
        assert!(
            (sum[k] - mag * vol * dir[k]).abs() <= 1e-9 * mag * vol,
            "resultant {k}: {} vs {}",
            sum[k],
            mag * vol * dir[k]
        );
    }
    let expected = [
        centroid[1] * mag * vol * dir[2] - centroid[2] * mag * vol * dir[1],
        centroid[2] * mag * vol * dir[0] - centroid[0] * mag * vol * dir[2],
        centroid[0] * mag * vol * dir[1] - centroid[1] * mag * vol * dir[0],
    ];
    for k in 0..3 {
        assert!(
            (moment[k] - expected[k]).abs() <= 1e-9 * mag * vol,
            "moment {k}: {} vs {}",
            moment[k],
            expected[k]
        );
    }
}

/// A `DofMap` built from explicit sets matches the model's map for the same
/// node sets, and the identity case is exactly `6n+d`.
#[test]
fn dof_map_matches_the_documented_layout() {
    use structural_analysis::{FULL_NODE_DOFS, TRANSLATIONS_ONLY_NODE_DOFS};

    assert_eq!(FULL_NODE_DOFS, 6);
    assert_eq!(TRANSLATIONS_ONLY_NODE_DOFS, 3);

    let identity = DofMap::from_sets(&[NodeDofSet::Full; 5]);
    assert!(identity.is_identity());
    assert_eq!(identity.n_global(), 30);
    for n in 0..5 {
        for d in 0..6 {
            assert_eq!(identity.index(n, d), 6 * n + d);
        }
    }

    let mixed = DofMap::from_sets(&[
        NodeDofSet::TranslationsOnly,
        NodeDofSet::Full,
        NodeDofSet::TranslationsOnly,
    ]);
    assert!(mixed.is_compacted());
    assert_eq!(mixed.n_global(), 12);
    assert_eq!(mixed.index(0, 2), 2);
    assert!(!mixed.has_dof(0, 3));
    assert_eq!(mixed.index(1, 0), 3);
    assert_eq!(mixed.index(1, 5), 8);
    assert_eq!(mixed.index(2, 0), 9);
    assert_eq!(mixed.owner(9), (2, 0));
    assert_eq!(mixed.owner(8), (1, 5));
}
