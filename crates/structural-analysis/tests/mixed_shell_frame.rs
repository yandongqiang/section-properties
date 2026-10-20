//! Stage B4a-1: flat shells in the mixed 3-D frame assembly.
//!
//! Six acceptance gates:
//!
//! 1. `frame_only_subset_is_bit_identical` — adding shells to `FrameModel3D`
//!    must not perturb a frame-only model by a single bit.  The reference
//!    values were captured **at HEAD `3e79338`**, before `frame3d.rs` was
//!    touched, by solving the two models and printing every
//!    `f64::to_bits()` (see the `_BITS` constants; they are hex literals, not
//!    re-derived values).
//! 2. `shell_only_model_matches_shell_model` — a shells-only `FrameModel3D`
//!    reproduces `ShellModel` on the same mesh.
//! 3. `shell_patch_test_in_global_system` — an exact linear in-plane field on
//!    an inclined patch is passed through the global system unchanged.
//! 4. `reaction_equals_applied_load` — global force/moment equilibrium of the
//!    assembled system.
//! 5. `beam_shell_shared_node_continuity` — a member and a plate that share one
//!    node are on the same DOF, work is conserved, and the load really splits.
//! 6. `shell_stress_recovery_matches_shell_model` — `shell_stresses` equals
//!    `ShellModel::stresses` component by component.

#![allow(non_snake_case)]
#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    Dof3D, FemError, FrameAnalysisResult3D, FrameModel3D, FrameSection3D, ShellElementStress,
    ShellMaterial, ShellModel, element_global_stiffness,
};

fn steel() -> ShellMaterial {
    ShellMaterial::new(200.0e9, 0.3).unwrap()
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

fn rel_err(a: f64, b: f64, scale: f64) -> f64 {
    (a - b).abs() / scale.max(1.0)
}

// ---------------------------------------------------------------------------
// 1. Frame-only bit-exactness gate (captured at HEAD 3e79338)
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
fn frame_only_subset_is_bit_identical() {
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
// Shared mesh builders
// ---------------------------------------------------------------------------

/// A flat `n × n` plate over `[0,a]²` built identically in both packages, so
/// node/element indices line up: node `j*(n+1)+i`.
fn flat_plate(n: usize, a: f64, t: f64, mat: ShellMaterial) -> (FrameModel3D, ShellModel) {
    let mut frame = FrameModel3D::new();
    let mut shell = ShellModel::new();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (a * i as f64 / n as f64, a * j as f64 / n as f64);
            let nf = frame.add_node(x, y, 0.0).unwrap();
            let ns = shell.add_node(x, y, 0.0).unwrap();
            assert_eq!(nf, ns, "node numbering must match");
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
            frame.add_shell_quad4(ns, mat, t).unwrap();
            shell.add_quad4(ns, mat, t).unwrap();
        }
    }
    (frame, shell)
}

/// Flat `n × n` clamped-edge plate: every boundary node is fully fixed and a
/// transverse point load acts at the centre.  Returns the frame model, the
/// shell model and the centre node index.
fn clamped_plate(n: usize, t: f64, p: f64) -> (FrameModel3D, ShellModel, usize) {
    let (mut frame, mut shell) = flat_plate(n, 1.0, t, steel());
    let boundary = |i: usize, j: usize| i == 0 || i == n || j == 0 || j == n;
    for j in 0..=n {
        for i in 0..=n {
            if boundary(i, j) {
                let node = j * (n + 1) + i;
                frame.fix_node(node).unwrap();
                shell.fix(node, [true; 6]).unwrap();
            }
        }
    }
    let centre = (n / 2) * (n + 1) + (n / 2);
    frame
        .add_nodal_load(centre, 0.0, 0.0, -p, 0.0, 0.0, 0.0)
        .unwrap();
    shell
        .nodal_load(centre, [0.0, 0.0, -p, 0.0, 0.0, 0.0])
        .unwrap();
    (frame, shell, centre)
}

// ---------------------------------------------------------------------------
// 2. Shells-only model == ShellModel
// ---------------------------------------------------------------------------

#[test]
fn shell_only_model_matches_shell_model() {
    let (frame, shell, _centre) = clamped_plate(4, 0.05, 1e3);

    let fr = frame.solve().unwrap();
    let sr = shell.solve().unwrap();

    assert_eq!(fr.n_nodes, 25);
    let mut du = 0.0_f64;
    for node in 0..25 {
        for d in 0..6 {
            du = du.max((fr.displacements[6 * node + d] - sr.displacements[node][d]).abs());
        }
    }
    let u_scale = sr
        .displacements
        .iter()
        .flatten()
        .fold(0.0_f64, |a, b| a.max(b.abs()));
    assert!(u_scale > 1e-9, "expected a non-trivial displacement");
    assert!(
        du <= 1e-12 * u_scale,
        "displacements: max |Δ| = {du:.3e} > {:.3e}",
        1e-12 * u_scale
    );

    let mut dr = 0.0_f64;
    for node in 0..25 {
        for d in 0..6 {
            dr = dr.max((fr.reactions[6 * node + d] - sr.reactions[node][d]).abs());
        }
    }
    let r_scale = sr
        .reactions
        .iter()
        .flatten()
        .fold(0.0_f64, |a, b| a.max(b.abs()));
    assert!(r_scale > 1e-3, "expected a non-trivial reaction");
    assert!(
        dr <= 1e-9 * r_scale,
        "reactions: max |Δ| = {dr:.3e} > {:.3e}",
        1e-9 * r_scale
    );
}

// ---------------------------------------------------------------------------
// 3. Patch test in the global system
// ---------------------------------------------------------------------------

/// Orthonormal rotation about `axis` by `angle` (Rodrigues).
fn rotation(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
    let n = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    let (x, y, z) = (axis[0] / n, axis[1] / n, axis[2] / n);
    let (c, s) = (angle.cos(), angle.sin());
    let t = 1.0 - c;
    [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
}

fn apply(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[test]
fn shell_patch_test_in_global_system() {
    // Inclined 2×2 patch: a unit square mapped rigidly into space, so the
    // element frames are exactly the local ones and a linear field is
    // representable.
    let rot = rotation([1.0, 2.0, 3.0], 0.7);
    let t = [1.0, -2.0, 0.5];
    let place = |x: f64, y: f64| {
        let p = apply(&rot, [x, y, 0.0]);
        [p[0] + t[0], p[1] + t[1], p[2] + t[2]]
    };
    let ex = apply(&rot, [1.0, 0.0, 0.0]);

    let (e, nu, thick) = (200e9, 0.3, 0.05);
    let eps = 1.0e-3;

    let mut m = FrameModel3D::new();
    for j in 0..3 {
        for i in 0..3 {
            let p = place(0.5 * i as f64, 0.5 * j as f64);
            assert_eq!(m.add_node(p[0], p[1], p[2]).unwrap(), j * 3 + i);
        }
    }
    for j in 0..2 {
        for i in 0..2 {
            m.add_shell_quad4(
                [j * 3 + i, j * 3 + i + 1, (j + 1) * 3 + i + 1, (j + 1) * 3 + i],
                ShellMaterial::new(e, nu).unwrap(),
                thick,
            )
            .unwrap();
        }
    }

    // Prescribe the exact field `u = ε·x_local·ex` (rotations zero) on every
    // boundary node; the interior node is free and must reproduce it.
    for j in 0..3 {
        for i in 0..3 {
            if i == 1 && j == 1 {
                continue;
            }
            let node = j * 3 + i;
            let x_local = 0.5 * i as f64;
            for d in 0..3 {
                let value = eps * x_local * ex[d];
                m.fix_dof(node, Dof3D::ALL[d], value).unwrap();
            }
            for d in 3..6 {
                m.fix_dof(node, Dof3D::ALL[d], 0.0).unwrap();
            }
        }
    }

    let result = m.solve().unwrap();
    let interior = 4;

    // Interface node reproduces the linear field.
    let u_scale = eps * 0.5;
    for d in 0..3 {
        let expected = eps * 0.5 * ex[d];
        let got = result.displacement(interior, Dof3D::ALL[d]).unwrap();
        assert!(
            (got - expected).abs() <= 1e-12 * u_scale,
            "interior u[{d}] = {got:.6e}, expected {expected:.6e}"
        );
    }
    // ... and its rotations are zero (an in-plane stretch carries no rotation).
    for d in 3..6 {
        let got = result.displacement(interior, Dof3D::ALL[d]).unwrap();
        assert!(got.abs() <= 1e-12, "interior rotation {d} = {got:.3e}");
    }

    // Constitutive membrane stress, uniform over the patch.
    let sigma_ref = e / (1.0 - nu * nu) * eps;
    let stresses = m.shell_stresses(&result).unwrap();
    assert_eq!(stresses.len(), 4);
    for (elem_idx, s) in stresses.iter().enumerate() {
        for (node_idx, mem) in s.membrane.iter().enumerate() {
            let rel = (mem.xx - sigma_ref).abs() / sigma_ref;
            assert!(
                rel <= 1e-6,
                "element {elem_idx} node {node_idx}: σxx {:.6e} vs {sigma_ref:.6e} (rel {rel:.3e})",
                mem.xx
            );
        }
        for bending in &s.bending {
            for (label, val) in [
                ("mx", bending.mx),
                ("my", bending.my),
                ("mxy", bending.mxy),
            ] {
                assert!(
                    val.abs() <= 1e-6 * thick * thick * sigma_ref,
                    "element {elem_idx}: {label} = {val:.3e} (expected ~0)"
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Equilibrium of the assembled system
// ---------------------------------------------------------------------------

#[test]
fn reaction_equals_applied_load() {
    // 2×2 plate, clamped boundary, one node carrying a force and a moment.
    //
    // The applied moment is taken **in the plate's plane** (`mx`, `my`): a
    // moment about the plate normal (`mz`) is absorbed entirely by the
    // element's artificial drilling spring, so it never reaches the supports
    // and cannot balance — that is measured separately below.
    let (mut m, _, _) = clamped_plate(2, 0.2, 0.0);
    let node = 4; // centre
    let f = [100.0, -250.0, 400.0];
    let mom = [30.0, -20.0, 0.0];
    m.add_nodal_load(node, f[0], f[1], f[2], mom[0], mom[1], mom[2])
        .unwrap();
    let r = m.solve().unwrap();

    let coords = |n: usize| {
        let p = m.node(n).unwrap();
        [p.x(), p.y(), p.z()]
    };
    let centre = coords(node);

    // ΣR + ΣF = 0
    let mut sum_r = [0.0_f64; 3];
    for n in 0..m.n_nodes() {
        for d in 0..3 {
            sum_r[d] += r.reactions[6 * n + d];
        }
    }
    let f_norm = f.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
    for d in 0..3 {
        let residual = sum_r[d] + f[d];
        assert!(
            residual.abs() <= 1e-9 * f_norm.max(1.0),
            "force equilibrium component {d}: |ΣR+ΣF| = {residual:.3e}"
        );
    }

    // Σ(r×R) + ΣM_R + Σ(r×F) + ΣM_F = 0
    let mut sum_m = [0.0_f64; 3];
    for n in 0..m.n_nodes() {
        let p = coords(n);
        let rf = [r.reactions[6 * n], r.reactions[6 * n + 1], r.reactions[6 * n + 2]];
        let rm = [
            r.reactions[6 * n + 3],
            r.reactions[6 * n + 4],
            r.reactions[6 * n + 5],
        ];
        let cr = [
            p[1] * rf[2] - p[2] * rf[1],
            p[2] * rf[0] - p[0] * rf[2],
            p[0] * rf[1] - p[1] * rf[0],
        ];
        for d in 0..3 {
            sum_m[d] += cr[d] + rm[d];
        }
    }
    let cf = [
        centre[1] * f[2] - centre[2] * f[1],
        centre[2] * f[0] - centre[0] * f[2],
        centre[0] * f[1] - centre[1] * f[0],
    ];
    let m_scale = (mom.iter().fold(0.0_f64, |a, b| a.max(b.abs())))
        .max(cf.iter().fold(0.0_f64, |a, b| a.max(b.abs())));
    for d in 0..3 {
        let residual = sum_m[d] + cf[d] + mom[d];
        assert!(
            residual.abs() <= 1e-9 * m_scale.max(1.0),
            "moment equilibrium component {d}: |ΣM+ΣM_F| = {residual:.3e} (scale {m_scale:.3e})"
        );
    }
}

/// A moment about the plate **normal** is not equilibrated by the supports: it
/// is absorbed by the element's artificial drilling stiffness (`1e-3·G·t·A`),
/// which is a nodal spring with no coupling to the rest of the element.  This
/// pins that limitation down instead of letting it look like a solver bug.
#[test]
fn moment_about_plate_normal_is_absorbed_by_drilling() {
    let (mut m, _, _) = clamped_plate(2, 0.2, 0.0);
    let node = 4;
    let mz = 50.0;
    m.add_nodal_load(node, 0.0, 0.0, 0.0, 0.0, 0.0, mz)
        .unwrap();
    let r = m.solve().unwrap();

    let coords = |n: usize| {
        let p = m.node(n).unwrap();
        [p.x(), p.y(), p.z()]
    };
    let centre = coords(node);
    let mut sum = [0.0_f64; 3];
    for n in 0..m.n_nodes() {
        let p = coords(n);
        let rf = [r.reactions[6 * n], r.reactions[6 * n + 1], r.reactions[6 * n + 2]];
        sum[0] += p[1] * rf[2] - p[2] * rf[1] + r.reactions[6 * n + 3];
        sum[1] += p[2] * rf[0] - p[0] * rf[2] + r.reactions[6 * n + 4];
        sum[2] += p[0] * rf[1] - p[1] * rf[0] + r.reactions[6 * n + 5];
    }
    let cf = [
        centre[1] * 0.0 - centre[2] * 0.0,
        centre[2] * 0.0 - centre[0] * 0.0,
        centre[0] * 0.0 - centre[1] * 0.0,
    ];
    // Everything but the applied `mz` balances exactly; `mz` is missing.
    assert!((sum[0] + cf[0]).abs() <= 1e-9 * mz);
    assert!((sum[1] + cf[1]).abs() <= 1e-9 * mz);
    let imbalance = sum[2] + cf[2] + mz;
    assert!(
        (imbalance - mz).abs() <= 1e-9 * mz,
        "expected the drilling spring to absorb the whole mz: imbalance {imbalance:.6e} vs mz {mz:.6e}"
    );
    // ... and the moment does not propagate: only the loaded node's own
    // drilling DOF rotates, by exactly `mz / (4·k_drill)` for this 2×2 mesh.
    let g = 200e9 / (2.0 * (1.0 + 0.3));
    let k_drill_mesh = 4.0 * 1.0e-3 * g * 0.2 * 0.25; // four quads of area 0.25
    let expected = mz / k_drill_mesh;
    let got = r.displacements[6 * node + 5];
    assert!(
        (got - expected).abs() <= 1e-9 * expected,
        "centre rz = {got:.6e}, expected mz/k_drill = {expected:.6e}"
    );
    let mut elsewhere = 0.0_f64;
    for n in 0..m.n_nodes() {
        for d in 0..6 {
            if n == node && d == 5 {
                continue;
            }
            elsewhere = elsewhere.max(r.displacements[6 * n + d].abs());
        }
    }
    assert!(
        elsewhere <= 1e-12 * mz,
        "normal moment leaked into the model: max other |u| = {elsewhere:.3e}"
    );
}

// ---------------------------------------------------------------------------
// 5. Member/plate continuity at a shared node
// ---------------------------------------------------------------------------

#[test]
fn beam_shell_shared_node_continuity() {
    let mat = steel();
    let thick = 0.05;
    // 2×2 plate in z = 0 over [0,1]², clamped along x = 1; node S = (0,0,0) is
    // shared with a vertical member of length 1.
    let (mut m, _) = flat_plate(2, 1.0, thick, mat);
    for j in 0..3 {
        m.fix_node(j * 3 + 2).unwrap();
    }
    let S = 0;
    let T = m.add_node(0.0, 0.0, 1.0).unwrap();
    // A member flexible enough that the plate carries a comparable share of
    // the strain energy.
    let section = phase134_section();
    m.add_member(S, T, section, [0.0, 1.0, 0.0]).unwrap();
    let F = 1.0e3;
    m.add_nodal_load(T, F, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();
    let n_shells = m.n_shells();
    assert_eq!(n_shells, 4);

    // --- work identity `2U = fᵀu` over the **global** element blocks -------
    let mut two_u_shell = 0.0_f64;
    for si in 0..n_shells {
        let elem = *m.shell(si).unwrap();
        let coords = [
            node_coords(&m, elem.nodes[0]),
            node_coords(&m, elem.nodes[1]),
            node_coords(&m, elem.nodes[2]),
            node_coords(&m, elem.nodes[3]),
        ];
        let k = element_global_stiffness(&elem, &coords).unwrap();
        let u = gather(&r, &elem.nodes);
        for a in 0..24 {
            for b in 0..24 {
                two_u_shell += u[a] * k[a * 24 + b] * u[b];
            }
        }
    }
    let (mi, mj, km) = {
        let member = m.member(0).unwrap();
        let (pi, pj) = member_coords(&m, member);
        (
            member.node_i(),
            member.node_j(),
            member.global_stiffness(pi, pj).unwrap(),
        )
    };
    let um = gather2(&r, mi, mj);
    let mut two_u_member = 0.0_f64;
    for a in 0..12 {
        for b in 0..12 {
            two_u_member += um[a] * km[a][b] * um[b];
        }
    }
    let two_u = two_u_shell + two_u_member;
    let f_dot_u = F * r.displacements[6 * T];
    let work_res = (two_u - f_dot_u).abs();
    let work_scale = two_u.abs().max(f_dot_u.abs());
    assert!(
        work_res <= 1e-10 * work_scale,
        "work identity: |2U − fᵀu| = {work_res:.3e} (2U = {two_u:.6e}, fᵀu = {f_dot_u:.6e})"
    );
    let shell_energy_share = two_u_shell.abs() / (two_u_shell.abs() + two_u_member.abs());
    println!(
        "strain energy split: shell {:.2}% / member {:.2}% (2U_shell = {two_u_shell:.6e}, \
         2U_member = {two_u_member:.6e})",
        100.0 * shell_energy_share,
        100.0 * (1.0 - shell_energy_share)
    );
    assert!(
        shell_energy_share > 0.05 && shell_energy_share < 0.95,
        "load must genuinely split, got {:.2}% in the plate",
        100.0 * shell_energy_share
    );

    // --- the load really splits between the member and the plate ----------
    //
    // Note: the member's base shear is statically determined by the tip load
    // (a load-free two-node element has self-equilibrated end forces), so the
    // two `> 0.05·F` checks below only prove that the plate takes real force
    // at all.  The strain-energy split above is the quantitative measure of
    // how the work is divided, and it is what the member/plate stiffness
    // ratio controls.
    let mut member_force_at_s = [0.0_f64; 3];
    let mut member_moment_at_s = [0.0_f64; 3];
    for a in 0..3 {
        for b in 0..12 {
            member_force_at_s[a] += km[a][b] * um[b];
            member_moment_at_s[a] += km[a + 3][b] * um[b];
        }
    }

    let elem = *m.shell(0).unwrap(); // quad [0, 1, 4, 3] contains S = 0
    let coords = [
        node_coords(&m, elem.nodes[0]),
        node_coords(&m, elem.nodes[1]),
        node_coords(&m, elem.nodes[2]),
        node_coords(&m, elem.nodes[3]),
    ];
    let k = element_global_stiffness(&elem, &coords).unwrap();
    let u = gather(&r, &elem.nodes);
    let mut shell_force_at_s = [0.0_f64; 3];
    for a in 0..3 {
        for b in 0..24 {
            shell_force_at_s[a] += k[a * 24 + b] * u[b];
        }
    }

    let norm3 = |v: &[f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let member_share = norm3(&member_force_at_s) / F;
    let shell_share = norm3(&shell_force_at_s) / F;
    println!(
        "work identity residual = {work_res:.3e} (scale {work_scale:.3e}, rel {:.3e}); \
         member base force {:?} ({:.2}% of F); shell node force {:?} ({:.2}% of F); \
         member base moment {:?}",
        work_res / work_scale,
        member_force_at_s,
        100.0 * member_share,
        shell_force_at_s,
        100.0 * shell_share,
        member_moment_at_s
    );
    assert!(
        member_share > 0.05,
        "member base force {:?} is {:.2}% of F",
        member_force_at_s,
        100.0 * member_share
    );
    assert!(
        shell_share > 0.05,
        "shell nodal force {:?} is {:.2}% of F",
        shell_force_at_s,
        100.0 * shell_share
    );
    // Node S is unloaded, so the two internal forces must cancel.
    for d in 0..3 {
        let sum = member_force_at_s[d] + shell_force_at_s[d];
        assert!(
            sum.abs() <= 1e-9 * F,
            "node S equilibrium component {d}: {sum:.3e}"
        );
    }

    // --- rigid-body variant ----------------------------------------------
    // Every DOF prescribed to a rigid motion, rotation taken in the plate's
    // plane (a rotation with a component about the plate normal is resisted by
    // the drilling regularisation, see `shell_global_stiffness`).
    let (mut m, _) = flat_plate(2, 1.0, thick, mat);
    let S = 0;
    let T = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_member(S, T, section, [0.0, 1.0, 0.0]).unwrap();

    let trans = [1.0, -2.0, 0.5];
    let theta = [3.0e-4, -2.0e-4, 0.0];
    let rigid = |p: [f64; 3]| {
        [
            trans[0] + theta[1] * p[2] - theta[2] * p[1],
            trans[1] + theta[2] * p[0] - theta[0] * p[2],
            trans[2] + theta[0] * p[1] - theta[1] * p[0],
        ]
    };
    let mut max_u = 0.0_f64;
    for n in 0..m.n_nodes() {
        let p = node_coords(&m, n);
        let u = rigid(p);
        max_u = max_u.max(u[0].abs().max(u[1].abs()).max(u[2].abs()));
        for d in 0..3 {
            m.fix_dof(n, Dof3D::ALL[d], u[d]).unwrap();
        }
        for d in 0..3 {
            m.fix_dof(n, Dof3D::ALL[3 + d], theta[d]).unwrap();
        }
    }

    // max(diag K), summed exactly as the assembly does.
    let mut diag = vec![0.0_f64; m.n_dof()];
    for si in 0..m.n_shells() {
        let elem = *m.shell(si).unwrap();
        let coords = [
            node_coords(&m, elem.nodes[0]),
            node_coords(&m, elem.nodes[1]),
            node_coords(&m, elem.nodes[2]),
            node_coords(&m, elem.nodes[3]),
        ];
        let k = element_global_stiffness(&elem, &coords).unwrap();
        for (i, &n) in elem.nodes.iter().enumerate() {
            for d in 0..6 {
                diag[6 * n + d] += k[(6 * i + d) * 24 + 6 * i + d];
            }
        }
    }
    for (i, n) in [mi, mj].into_iter().enumerate() {
        for d in 0..6 {
            diag[6 * n + d] += km[6 * i + d][6 * i + d];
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
    let end_forces = max_abs(&r.member_end_forces.iter().flatten().copied().collect::<Vec<_>>());
    assert!(end_forces < 1e-6, "rigid motion: end force {end_forces:.3e}");
    let vm = m
        .shell_stresses(&r)
        .unwrap()
        .iter()
        .fold(0.0_f64, |a, s| a.max(s.max_von_mises()));
    assert!(vm < 1.0, "rigid motion: membrane {vm:.3e} Pa");
}

// ---------------------------------------------------------------------------
// 6. Stress recovery
// ---------------------------------------------------------------------------

#[test]
fn shell_stress_recovery_matches_shell_model() {
    let (frame, shell, _c) = clamped_plate(4, 0.05, 1e3);
    let fr = frame.solve().unwrap();
    let sr = shell.solve().unwrap();

    let got: Vec<ShellElementStress> = frame.shell_stresses(&fr).unwrap();
    assert_eq!(got.len(), sr.stresses.len());

    // Per-component scale over the whole field.
    let mut scale = [0.0_f64; 6];
    for s in &sr.stresses {
        for i in 0..4 {
            let vals = [
                s.membrane[i].xx,
                s.membrane[i].yy,
                s.membrane[i].xy,
                s.bending[i].mx,
                s.bending[i].my,
                s.bending[i].mxy,
            ];
            for (k, v) in vals.iter().enumerate() {
                scale[k] = scale[k].max(v.abs());
            }
        }
    }

    let mut worst = 0.0_f64;
    for (ei, (a, b)) in got.iter().zip(sr.stresses.iter()).enumerate() {
        for i in 0..4 {
            let pairs = [
                (a.membrane[i].xx, b.membrane[i].xx, 0),
                (a.membrane[i].yy, b.membrane[i].yy, 1),
                (a.membrane[i].xy, b.membrane[i].xy, 2),
                (a.bending[i].mx, b.bending[i].mx, 3),
                (a.bending[i].my, b.bending[i].my, 4),
                (a.bending[i].mxy, b.bending[i].mxy, 5),
            ];
            for (x, y, k) in pairs {
                let err = rel_err(x, y, scale[k]);
                worst = worst.max(err);
                assert!(
                    err <= 1e-12,
                    "element {ei} node {i} component {k}: {x:.6e} vs {y:.6e} (rel {err:.3e})"
                );
            }
        }
    }
    println!("max relative stress discrepancy = {worst:.3e}");
}

// ---------------------------------------------------------------------------
// 7. Modal / buckling refuse models with shells
// ---------------------------------------------------------------------------

#[test]
fn modal_and_buckling_refuse_mixed_models() {
    // Same shared-node plate/member model as the continuity test (a single
    // corner-clamped quad is singular for this element family, in `ShellModel`
    // as well, so use a genuinely supported plate).
    let (mut m, _) = flat_plate(2, 1.0, 0.05, steel());
    for j in 0..3 {
        m.fix_node(j * 3 + 2).unwrap();
    }
    let T = m.add_node(0.0, 0.0, 1.0).unwrap();
    m.add_member(0, T, phase134_section(), [0.0, 1.0, 0.0]).unwrap();
    m.add_nodal_load(T, 1e3, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    assert_eq!(m.n_shells(), 4);

    let err = m.modal(2).unwrap_err();
    match &err {
        FemError::InvalidModel(msg) => {
            assert!(msg.contains("shell"), "modal error must name shells: {msg}");
            assert!(msg.contains("mass"), "modal error must say why: {msg}");
        }
        other => panic!("modal: unexpected error {other:?}"),
    }
    println!("modal error: {err}");

    let err = m.buckling(2).unwrap_err();
    match &err {
        FemError::InvalidModel(msg) => {
            assert!(msg.contains("shell"), "buckling error must name shells: {msg}");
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
// Small helpers used by the continuity test
// ---------------------------------------------------------------------------

fn node_coords(m: &FrameModel3D, n: usize) -> [f64; 3] {
    let p = m.node(n).unwrap();
    [p.x(), p.y(), p.z()]
}

fn tuple(p: [f64; 3]) -> (f64, f64, f64) {
    (p[0], p[1], p[2])
}

fn gather(r: &FrameAnalysisResult3D, nodes: &[usize; 4]) -> [f64; 24] {
    let mut u = [0.0; 24];
    for (i, &n) in nodes.iter().enumerate() {
        for d in 0..6 {
            u[6 * i + d] = r.displacements[6 * n + d];
        }
    }
    u
}

fn gather2(r: &FrameAnalysisResult3D, ni: usize, nj: usize) -> [f64; 12] {
    let mut u = [0.0; 12];
    for d in 0..6 {
        u[d] = r.displacements[6 * ni + d];
        u[6 + d] = r.displacements[6 * nj + d];
    }
    u
}

fn member_coords(
    m: &FrameModel3D,
    e: &structural_analysis::FrameElement3D,
) -> ((f64, f64, f64), (f64, f64, f64)) {
    (
        tuple(node_coords(m, e.node_i())),
        tuple(node_coords(m, e.node_j())),
    )
}
