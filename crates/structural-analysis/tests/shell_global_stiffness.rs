//! Stage B4a-0: the shell element's **global** 24×24 stiffness and its global
//! stress recovery, exposed for mixed assembly into a 3-D frame model.
//!
//! The two invariants checked here are the ones an assembly depends on:
//!
//! 1. rigid-body modes produce no force in the **global** frame (a transposed
//!    3×3 block still looks symmetric, so only a tilted element catches it);
//! 2. `K_g·u_e` reproduces `ShellModel`'s reaction `K·u − f`, i.e. the
//!    exposed matrix is the one the shell solver actually assembles.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    FemError, ShellElement, ShellMaterial, ShellModel, element_global_stiffness,
    element_stress_global,
};

fn steel() -> ShellMaterial {
    ShellMaterial::new(200.0e9, 0.3).unwrap()
}

/// An orthonormal element frame that is not aligned with any global axis.
fn tilted_basis() -> ([f64; 3], [f64; 3], [f64; 3]) {
    let unit = |a: [f64; 3]| {
        let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        [a[0] / n, a[1] / n, a[2] / n]
    };
    let ex = unit([1.0, 0.6, 0.35]);
    let raw = [-0.4, 1.0, 0.25];
    let d = raw[0] * ex[0] + raw[1] * ex[1] + raw[2] * ex[2];
    let ey = unit([raw[0] - d * ex[0], raw[1] - d * ex[1], raw[2] - d * ex[2]]);
    let ez = cross(ex, ey);
    (ex, ey, ez)
}

/// A **planar** but tilted quadrilateral: a `2.1 × 1.4` rectangle mapped
/// through the tilted frame.  Planar (so the element is used inside its
/// assumptions) yet no global axis is an element axis.
fn tilted_coords() -> [[f64; 3]; 4] {
    let (ex, ey, _) = tilted_basis();
    let t = [0.3, -0.2, 0.7];
    let local = [(0.0, 0.0), (2.1, 0.0), (2.1, 1.4), (0.0, 1.4)];
    let mut out = [[0.0; 3]; 4];
    for (i, (x, y)) in local.iter().enumerate() {
        for k in 0..3 {
            out[i][k] = t[k] + x * ex[k] + y * ey[k];
        }
    }
    out
}

/// Area of the (planar) quadrilateral.
fn quad_area(coords: &[[f64; 3]; 4]) -> f64 {
    let d1 = [
        coords[2][0] - coords[0][0],
        coords[2][1] - coords[0][1],
        coords[2][2] - coords[0][2],
    ];
    let d2 = [
        coords[3][0] - coords[1][0],
        coords[3][1] - coords[1][1],
        coords[3][2] - coords[1][2],
    ];
    0.5 * {
        let c = cross(d1, d2);
        (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt()
    }
}

fn tilted_element() -> ShellElement {
    ShellElement {
        nodes: [0, 1, 2, 3],
        material: steel(),
        thickness: 0.1,
        shear_correction: 5.0 / 6.0,
    }
}

fn mat_vec(k: &[f64; 576], v: &[f64; 24]) -> [f64; 24] {
    let mut out = [0.0; 24];
    for i in 0..24 {
        let mut s = 0.0;
        for j in 0..24 {
            s += k[i * 24 + j] * v[j];
        }
        out[i] = s;
    }
    out
}

fn max_abs(v: &[f64]) -> f64 {
    v.iter().fold(0.0_f64, |a, b| a.max(b.abs()))
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[test]
fn shell_kg_reproduces_rigid_body_modes() {
    let coords = tilted_coords();
    let elem = tilted_element();
    let kg = element_global_stiffness(&elem, &coords).unwrap();

    let max_k = kg.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
    assert!(max_k > 0.0);

    let (_, _, n) = tilted_basis();
    let g = elem.material.e() / (2.0 * (1.0 + elem.material.nu()));
    // The flat shell's drilling regularisation, `DRILL_FACTOR = 1e-3` in
    // `shell.rs`: the only part of a rigid rotation that carries force.
    let k_drill = 1.0e-3 * g * elem.thickness * quad_area(&coords);

    // Three unit translations.
    for d in 0..3 {
        let mut v = [0.0; 24];
        for i in 0..4 {
            v[6 * i + d] = 1.0;
        }
        let residual = max_abs(&mat_vec(&kg, &v));
        let bound = 1e-9 * max_k * max_abs(&v);
        assert!(
            residual <= bound,
            "translation {d}: residual {residual:.3e} > bound {bound:.3e}"
        );
    }

    // Three unit rotations `u = θ × r`, nodal rotations `= θ`.  The drilling
    // penalty on the rotation component about the element normal is subtracted
    // analytically (see `shell_kg_normal_rotation_is_the_drilling_penalty`):
    // the remainder is what the global rotation blocks must annihilate, and a
    // transposed block cannot survive it.
    for d in 0..3 {
        let mut theta = [0.0; 3];
        theta[d] = 1.0;
        let mut v = [0.0; 24];
        for i in 0..4 {
            let u = cross(theta, coords[i]);
            for k in 0..3 {
                v[6 * i + k] = u[k];
            }
            v[6 * i + 3 + d] = 1.0;
        }
        let r = mat_vec(&kg, &v);

        let theta_dot_n = theta[0] * n[0] + theta[1] * n[1] + theta[2] * n[2];
        let mut residual = 0.0_f64;
        for i in 0..4 {
            for k in 0..3 {
                residual = residual.max(r[6 * i + k].abs());
                let drilling = k_drill * theta_dot_n * n[k];
                residual = residual.max((r[6 * i + 3 + k] - drilling).abs());
            }
        }
        let bound = 1e-9 * max_k * max_abs(&v);
        assert!(
            residual <= bound,
            "rotation {d}: residual {residual:.3e} > bound {bound:.3e} \
             (max |K| = {max_k:.3e}, max |v| = {:.3e}, θ·n = {theta_dot_n:.3e})",
            max_abs(&v)
        );
    }
}

/// Rotation about the element **normal** is not a zero-energy mode of a flat
/// shell: the drilling DOF is stabilised by an artificial `1e-3·G·t·A`
/// stiffness, so `K_g·v` returns exactly that moment at every node.
///
/// This pins the magnitude of the regularisation (and the stress-free part of
/// the mode), which is what the mixed assembly relies on; it is also why a
/// member framing into a plate looks torsionally weak about the plate normal.
#[test]
fn shell_kg_normal_rotation_is_the_drilling_penalty() {
    let coords = tilted_coords();
    let elem = tilted_element();
    let kg = element_global_stiffness(&elem, &coords).unwrap();
    let max_k = kg.iter().fold(0.0_f64, |a, b| a.max(b.abs()));

    let (_, _, n) = tilted_basis();
    let g = elem.material.e() / (2.0 * (1.0 + elem.material.nu()));
    // DRILL_FACTOR in `shell.rs`.
    let k_drill = 1.0e-3 * g * elem.thickness * quad_area(&coords);

    // Rotation purely about the element normal.
    let theta = n;
    let mut v = [0.0; 24];
    for i in 0..4 {
        let u = cross(theta, coords[i]);
        for k in 0..3 {
            v[6 * i + k] = u[k];
            v[6 * i + 3 + k] = theta[k];
        }
    }
    let r = mat_vec(&kg, &v);
    let bound = 1e-9 * max_k * max_abs(&v);

    // Expected: no force, and the drilling moment `k_drill·(θ·n)·n` per node.
    let mut worst = 0.0_f64;
    for i in 0..4 {
        for k in 0..3 {
            worst = worst.max((r[6 * i + k]).abs());
            worst = worst.max((r[6 * i + 3 + k] - k_drill * n[k]).abs());
        }
    }
    assert!(
        worst <= bound,
        "normal rotation: |K_g·v − k_drill·n| = {worst:.3e} > {bound:.3e} \
         (k_drill = {k_drill:.3e})"
    );
    // The penalty must be small relative to the element stiffness, otherwise
    // the flat-shell model would be visibly over-stiff about the normal.
    assert!(
        k_drill < 1e-2 * max_k,
        "k_drill = {k_drill:.3e}, max|K| = {max_k:.3e}"
    );
}

#[test]
fn shell_kg_matches_shell_model_reaction() {
    let coords = tilted_coords();
    let elem = tilted_element();
    let kg = element_global_stiffness(&elem, &coords).unwrap();

    // A non-rigid, non-symmetric displacement field: mixes translations and
    // rotations at every node.
    let mut u = [0.0_f64; 24];
    for k in 0..24 {
        u[k] = 1.0e-4 * (((k * 7 + 3) % 11) as f64 - 5.0);
    }

    // Prescribe every DOF: the shell model then returns `R = K·u − f` with
    // `f = 0`, i.e. its assembled stiffness applied to `u`.
    let mut m = ShellModel::new();
    for p in coords {
        m.add_node(p[0], p[1], p[2]).unwrap();
    }
    m.add_quad4(elem.nodes, elem.material, elem.thickness)
        .unwrap();
    for i in 0..4 {
        for d in 0..6 {
            m.prescribe(i, d, u[6 * i + d]).unwrap();
        }
    }
    let result = m.solve().unwrap();
    let reaction: Vec<f64> = result.reactions.iter().flatten().copied().collect();
    assert_eq!(reaction.len(), 24);

    let ku = mat_vec(&kg, &u);
    let scale = max_abs(&ku);
    assert!(
        scale > 1e6,
        "expected a non-trivial force scale, got {scale}"
    );

    let mut worst = 0.0_f64;
    for i in 0..24 {
        worst = worst.max((ku[i] - reaction[i]).abs());
    }
    let tol = 1e-10 * scale;
    assert!(
        worst <= tol,
        "K_g·u vs ShellModel reaction: max |Δ| = {worst:.3e} > {tol:.3e}"
    );
}

/// The exposed stress recovery consumes the same global DOF vector ordering as
/// the stiffness, and routes the DOFs through the element frame.
#[test]
fn shell_stress_global_matches_shell_model() {
    let coords = tilted_coords();
    let elem = tilted_element();
    let mut u = [0.0_f64; 24];
    for k in 0..24 {
        u[k] = 1.0e-5 * (((k * 5 + 2) % 13) as f64 - 6.0);
    }

    let mut m = ShellModel::new();
    for p in coords {
        m.add_node(p[0], p[1], p[2]).unwrap();
    }
    m.add_quad4(elem.nodes, elem.material, elem.thickness)
        .unwrap();
    for i in 0..4 {
        for d in 0..6 {
            m.prescribe(i, d, u[6 * i + d]).unwrap();
        }
    }
    let expected = &m.solve().unwrap().stresses[0];

    let got = element_stress_global(&elem, &coords, &u).unwrap();
    for i in 0..4 {
        for (a, b) in [
            (got.membrane[i].xx, expected.membrane[i].xx),
            (got.membrane[i].yy, expected.membrane[i].yy),
            (got.membrane[i].xy, expected.membrane[i].xy),
            (got.bending[i].mx, expected.bending[i].mx),
            (got.bending[i].my, expected.bending[i].my),
            (got.bending[i].mxy, expected.bending[i].mxy),
        ] {
            let scale = a.abs().max(b.abs()).max(1.0);
            assert!(
                (a - b).abs() <= 1e-12 * scale,
                "node {i}: {a:.6e} vs {b:.6e}"
            );
        }
    }
}

#[test]
fn shell_element_api_rejects_bad_input() {
    let elem = tilted_element();

    // Degenerate geometry: nodes 0 and 1 coincide.
    let coincident = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
    ];
    let err = element_global_stiffness(&elem, &coincident).unwrap_err();
    assert!(matches!(err, FemError::InvalidModel(_)), "{err:?}");

    // Zero area.
    let colinear = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [3.0, 0.0, 0.0],
    ];
    assert!(element_global_stiffness(&elem, &colinear).is_err());

    // Wrong DOF-vector length.
    let err = element_stress_global(&elem, &tilted_coords(), &[0.0; 23]).unwrap_err();
    assert!(matches!(err, FemError::InvalidInput(_)), "{err:?}");

    // The global stiffness is symmetric (each 6×6 node block pair mirrors).
    let kg = element_global_stiffness(&elem, &tilted_coords()).unwrap();
    let mut scale = 0.0_f64;
    for i in 0..24 {
        for j in 0..24 {
            scale = scale.max(kg[i * 24 + j].abs());
        }
    }
    for i in 0..24 {
        for j in 0..24 {
            let a = kg[i * 24 + j];
            let b = kg[j * 24 + i];
            assert!((a - b).abs() <= 1e-12 * scale, "K[{i}][{j}] not symmetric");
        }
    }
}
