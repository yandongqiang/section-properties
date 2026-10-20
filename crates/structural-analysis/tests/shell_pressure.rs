//! Stage B4a-3: uniform shell pressure loads in the mixed 3-D frame model.
//!
//! Six gates:
//!
//! 5. `consistent_loads_sum_to_pressure_times_area` — `Σ f_e = q·A·n` and, on a
//!    rectangle, exactly `q·A/4` per node along `n`; rotations exactly zero.
//! 6. `uniform_pressure_reactions_equal_the_total_force` — clamped square
//!    plate, `ΣR = −q·A·n`, no net moment about the centroid.
//! 7. `prepared_case_matches_direct_solve_with_pressure` — the pre-factored
//!    path sees the shell loads, so `prepare().solve_case()` equals
//!    `FrameSolver3D::from_model(..).solve()`.
//! 8. `pressure_patch_response` — a simply supported strip reproduces
//!    `5 q b⁴ / (384 D)` (plate-theory reference documented in the test).
//! 9. `pressure_shapes_membrane_and_bending` — a pressure on a **folded** plate
//!    produces both membrane and bending stress, along the element normal.
//! 10. `no_pressure_regressions` — a frame-only solve is bit-identical to the
//!     values captured at HEAD `3e79338`, and a shells-only model with no
//!     pressure still matches `ShellModel`.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    Dof3D, FrameAnalysisResult3D, FrameLoadCase3D, FrameLoadCombination3D, FrameModel3D,
    FrameSection3D, FrameShellLoad, ShellMaterial, ShellModel, element_pressure_load,
};

fn steel() -> ShellMaterial {
    ShellMaterial::new(200.0e9, 0.3).unwrap()
}

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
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

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// Sum of the translational components of a 24-component consistent load.
fn translational_resultant(f: &[f64; 24]) -> [f64; 3] {
    let mut s = [0.0_f64; 3];
    for i in 0..4 {
        for k in 0..3 {
            s[k] += f[6 * i + k];
        }
    }
    s
}

/// `n × n` square plate over `[0,a]²` in the `z = 0` plane, shells-only.
fn square_plate(n: usize, a: f64, t: f64) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    for j in 0..=n {
        for i in 0..=n {
            m.add_node(a * i as f64 / n as f64, a * j as f64 / n as f64, 0.0)
                .unwrap();
        }
    }
    for j in 0..n {
        for i in 0..n {
            m.add_shell_quad4(
                [
                    j * (n + 1) + i,
                    j * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i + 1,
                    (j + 1) * (n + 1) + i,
                ],
                steel(),
                t,
            )
            .unwrap();
        }
    }
    m
}

/// `n × n` clamped-edge plate with a uniform pressure on every shell.
fn clamped_plate(n: usize, t: f64, q: f64) -> FrameModel3D {
    let mut m = square_plate(n, 1.0, t);
    for j in 0..=n {
        for i in 0..=n {
            if i == 0 || i == n || j == 0 || j == n {
                m.fix_node(j * (n + 1) + i).unwrap();
            }
        }
    }
    for s in 0..m.n_shells() {
        m.add_shell_pressure(s, q).unwrap();
    }
    m
}

fn max_abs(v: impl Iterator<Item = f64>) -> f64 {
    v.fold(0.0_f64, |a, b| a.max(b.abs()))
}

// ---------------------------------------------------------------------------
// 5. Consistent nodal loads
// ---------------------------------------------------------------------------

#[test]
fn consistent_loads_sum_to_pressure_times_area() {
    // A tilted **rectangle**: side vectors `a·u` and `b·v` with u ⟂ v, so the
    // area is exactly `a·b` and the normal is exactly `u × v`.
    let a = 2.0;
    let b = 1.5;
    let u = [0.6, 0.8, 0.0];
    let v = [0.0, 0.0, 1.0];
    let p0 = [0.3, -0.4, 0.25];
    let au = [a * u[0], a * u[1], a * u[2]];
    let bv = [b * v[0], b * v[1], b * v[2]];
    let coords = [
        p0,
        [p0[0] + au[0], p0[1] + au[1], p0[2] + au[2]],
        [
            p0[0] + au[0] + bv[0],
            p0[1] + au[1] + bv[1],
            p0[2] + au[2] + bv[2],
        ],
        [p0[0] + bv[0], p0[1] + bv[1], p0[2] + bv[2]],
    ];

    let q = 1234.5_f64;
    let area = a * b;

    // Normal from the element's own winding:  n = (p2−p0) × (p3−p0) / |…|.
    let n_raw = cross(sub(coords[2], coords[0]), sub(coords[3], coords[0]));
    let n = [
        n_raw[0] / norm(n_raw),
        n_raw[1] / norm(n_raw),
        n_raw[2] / norm(n_raw),
    ];
    assert!((norm(n) - 1.0).abs() < 1e-12);

    let f = element_pressure_load(&coords, q).unwrap();
    let total = translational_resultant(&f);
    let scale = q * area;
    for k in 0..3 {
        let want = scale * n[k];
        assert!(
            (total[k] - want).abs() <= 1e-12 * scale,
            "Σf[{k}] = {:.17e}, q·A·n = {:.17e} (rel {:.3e})",
            total[k],
            want,
            (total[k] - want).abs() / scale
        );
    }

    // Rectangle → every node gets exactly a quarter.
    for i in 0..4 {
        for k in 0..3 {
            let want = scale * n[k] / 4.0;
            let got = f[6 * i + k];
            assert!(
                (got - want).abs() <= 1e-12 * scale,
                "node {i} component {k}: {got:.17e} vs {want:.17e}"
            );
        }
        for d in 3..6 {
            assert_eq!(
                f[6 * i + d],
                0.0,
                "node {i} rotation {d} must be exactly zero"
            );
        }
    }
    println!(
        "Σf = [{:.6e}, {:.6e}, {:.6e}], q·A·n = [{:.6e}, {:.6e}, {:.6e}], residual {:.3e}",
        total[0],
        total[1],
        total[2],
        scale * n[0],
        scale * n[1],
        scale * n[2],
        (0..3)
            .map(|k| (total[k] - scale * n[k]).abs())
            .fold(0.0, f64::max)
    );

    // A non-finite pressure is rejected, as is a degenerate element.
    assert!(element_pressure_load(&coords, f64::NAN).is_err());
    let flat = [[0.0, 0.0, 0.0]; 4];
    assert!(element_pressure_load(&flat, q).is_err());
}

// ---------------------------------------------------------------------------
// 6. Reactions equal the applied pressure force
// ---------------------------------------------------------------------------

#[test]
fn uniform_pressure_reactions_equal_the_total_force() {
    let (n, a, t, q) = (4usize, 1.0_f64, 0.05_f64, 1.0e4_f64);
    let m = clamped_plate(n, t, q);
    let total = q * a * a;
    let normal = [0.0, 0.0, 1.0]; // the plate lies in z = 0, nodes CCW from +z

    let r = m.solve().unwrap();

    // ΣR = − q·A·n
    let mut sum_r = [0.0_f64; 3];
    for node in 0..m.n_nodes() {
        for d in 0..3 {
            sum_r[d] += r.reactions[6 * node + d];
        }
    }
    for k in 0..3 {
        let want = -total * normal[k];
        assert!(
            (sum_r[k] - want).abs() <= 1e-12 * total,
            "ΣR[{k}] = {:.17e}, expected {:.17e} (rel {:.3e})",
            sum_r[k],
            want,
            (sum_r[k] - want).abs() / total
        );
    }

    // ΣM about the centroid ≈ 0 (symmetry: the load has no moment resultant
    // and the supports are symmetric).
    let c = [0.5, 0.5, 0.0];
    let mut sum_m = [0.0_f64; 3];
    for node in 0..m.n_nodes() {
        let p = m.node(node).unwrap();
        let pos = [p.x() - c[0], p.y() - c[1], p.z() - c[2]];
        let force = [
            r.reactions[6 * node],
            r.reactions[6 * node + 1],
            r.reactions[6 * node + 2],
        ];
        let moment = [
            r.reactions[6 * node + 3],
            r.reactions[6 * node + 4],
            r.reactions[6 * node + 5],
        ];
        let cr = cross(pos, force);
        for d in 0..3 {
            sum_m[d] += cr[d] + moment[d];
        }
    }
    let moment_scale = total * a;
    for d in 0..3 {
        assert!(
            sum_m[d].abs() <= 1e-10 * moment_scale,
            "ΣM[{d}] = {:.3e} (scale {moment_scale:.3e})",
            sum_m[d]
        );
    }
    println!(
        "ΣR = [{:.6e}, {:.6e}, {:.6e}] (exact −q·A); ΣM = [{:.3e}, {:.3e}, {:.3e}]",
        sum_r[0], sum_r[1], sum_r[2], sum_m[0], sum_m[1], sum_m[2]
    );
    assert_eq!(m.shell_loads().len(), n * n);
}

// ---------------------------------------------------------------------------
// 7. Prepared path sees the shell loads
// ---------------------------------------------------------------------------

fn assert_results_match(a: &FrameAnalysisResult3D, b: &FrameAnalysisResult3D, rel: f64) {
    assert_eq!(a.displacements.len(), b.displacements.len());
    assert_eq!(a.reactions.len(), b.reactions.len());
    let scale = max_abs(
        a.displacements
            .iter()
            .copied()
            .chain(a.reactions.iter().copied()),
    );
    assert!(scale > 0.0, "expected a non-trivial solution");
    for (i, (x, y)) in a.displacements.iter().zip(&b.displacements).enumerate() {
        assert!(
            (x - y).abs() <= rel * scale,
            "displacement {i}: {x:.17e} vs {y:.17e}"
        );
    }
    for (i, (x, y)) in a.reactions.iter().zip(&b.reactions).enumerate() {
        assert!(
            (x - y).abs() <= rel * scale,
            "reaction {i}: {x:.17e} vs {y:.17e}"
        );
    }
    assert_eq!(a.member_end_forces.len(), b.member_end_forces.len());
    for (i, (x, y)) in a
        .member_end_forces
        .iter()
        .zip(&b.member_end_forces)
        .enumerate()
    {
        for k in 0..12 {
            assert!((x[k] - y[k]).abs() <= rel * scale, "end force {i}[{k}]");
        }
    }
}

#[test]
fn prepared_case_matches_direct_solve_with_pressure() {
    let q = 1.0e4;
    let m = clamped_plate(4, 0.05, q);

    // Direct: the model carries the pressure.
    let direct = m.solve().unwrap();
    // Prepared: the *case* carries the same pressure.
    let mut case = FrameLoadCase3D::new("pressure only");
    for s in 0..m.n_shells() {
        case.add_shell_load(FrameShellLoad {
            shell: s,
            pressure: q,
        })
        .unwrap();
    }
    let prepared = m.prepare().unwrap();
    let case_result = prepared.solve_case(&case).unwrap();

    assert_eq!(case_result.case.shell_loads.len(), m.n_shells());
    assert_results_match(&direct, &case_result.result, 1e-10);

    // The prepared *combination* path scales shell loads too, and 1× the case
    // reproduces the same result.
    let mut combo = FrameLoadCombination3D::new("1.0 × pressure");
    combo.add_term(0, 1.0).unwrap();
    let combo_result = prepared
        .solve_combination(&combo, std::slice::from_ref(&case))
        .unwrap();
    assert_results_match(&direct, &combo_result.result, 1e-10);

    // 2× the pressure doubles the response (linearity check on the merged RHS).
    let mut doubled = FrameLoadCombination3D::new("2.0 × pressure");
    doubled.add_term(0, 2.0).unwrap();
    let two = prepared
        .solve_combination(&doubled, std::slice::from_ref(&case))
        .unwrap();
    for (i, (d, y)) in direct
        .displacements
        .iter()
        .zip(&two.result.displacements)
        .enumerate()
    {
        assert!(
            (2.0 * d - y).abs() <= 1e-10 * max_abs(direct.displacements.iter().copied()),
            "doubled displacement {i}: {y:.17e} vs 2×{d:.17e}"
        );
    }
    println!(
        "prepared vs direct: max |Δu| = {:.3e}, max |u| = {:.6e}",
        max_abs(
            direct
                .displacements
                .iter()
                .zip(&case_result.result.displacements)
                .map(|(a, b)| a - b)
        ),
        max_abs(direct.displacements.iter().copied())
    );
}

// ---------------------------------------------------------------------------
// 8. Simply supported strip against plate theory
// ---------------------------------------------------------------------------

/// Reference: an **infinitely long** strip of span `b` simply supported along
/// its two long edges and free at the ends, under uniform pressure `q`,
/// deforms in cylindrical bending (Timoshenko & Woinowsky-Krieger, *Theory of
/// Plates and Shells*, §30):
///
/// ```text
/// w_max = 5 q b⁴ / (384 D),   D = E t³ / (12 (1 − ν²))
/// ```
///
/// The FE model is a finite strip `L = 4 b` long, simply supported on
/// `y = 0` and `y = 1` (all `uz = 0`, rotations free), with the in-plane
/// motion restrained at `y = 0` only (`ux = uy = 0`); the ends `x = 0`, `x = L`
/// are free.  The deflection is sampled at mid-length `x = L/2`, two spans
/// away from the free ends, where the cylindrical-bending state has
/// developed.  Mindlin shear adds `≈ q b² / (8 κ G t)` (≈0.7% here) and the
/// Q4 discretisation is a little stiff, so a 5% band is a meaningful check.
#[test]
fn pressure_patch_response() {
    let (span, length, t, q) = (1.0_f64, 4.0_f64, 0.05_f64, 1.0e4_f64);
    let (nx, ny) = (20usize, 8usize);
    let e = 200.0e9;
    let nu = 0.3;

    let mut m = FrameModel3D::new();
    let idx = |i: usize, j: usize| j * (nx + 1) + i;
    for j in 0..=ny {
        for i in 0..=nx {
            m.add_node(
                length * i as f64 / nx as f64,
                span * j as f64 / ny as f64,
                0.0,
            )
            .unwrap();
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            m.add_shell_quad4(
                [idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)],
                steel(),
                t,
            )
            .unwrap();
        }
    }
    for i in 0..=nx {
        for j in [0usize, ny] {
            let node = idx(i, j);
            m.fix_dof(node, Dof3D::Uz, 0.0).unwrap();
            if j == 0 {
                m.fix_dof(node, Dof3D::Ux, 0.0).unwrap();
                m.fix_dof(node, Dof3D::Uy, 0.0).unwrap();
            }
        }
    }
    for s in 0..m.n_shells() {
        m.add_shell_pressure(s, q).unwrap();
    }

    let r = m.solve().unwrap();
    let mid = idx(nx / 2, ny / 2);
    let w = r.displacement(mid, Dof3D::Uz).unwrap();

    let d = e * t.powi(3) / (12.0 * (1.0 - nu * nu));
    let expected = 5.0 * q * span.powi(4) / (384.0 * d);
    let rel = (w - expected).abs() / expected;
    println!(
        "strip: w_mid = {w:.6e} m, 5qb⁴/384D = {expected:.6e} m, rel error {:.3}% (nodes {})",
        100.0 * rel,
        m.n_nodes()
    );
    assert!(
        rel <= 0.05,
        "mid-span {w:.6e} vs plate theory {expected:.6e} (rel {rel:.4})"
    );
    // The whole mid-length section deflects alike (cylindrical bending).
    let mut spread = 0.0_f64;
    for i in nx / 2 - 2..=nx / 2 + 2 {
        let wi = r.displacement(idx(i, ny / 2), Dof3D::Uz).unwrap();
        spread = spread.max((wi - w).abs());
    }
    assert!(
        spread <= 0.02 * w.abs(),
        "mid-span section is not cylindrical: spread {spread:.3e} vs w {w:.3e}"
    );
}

// ---------------------------------------------------------------------------
// 9. A pressure on a folded plate loads membrane *and* bending
// ---------------------------------------------------------------------------

#[test]
fn pressure_shapes_membrane_and_bending() {
    // Panel 1 lies in z = 0 (normal +z); panel 2 is inclined (normal
    // (−1, 0, 1)/√2).  Both normals point to the same "outside" face, so a
    // uniform pressure pushes down on panel 1 and down-left on panel 2 — the
    // fold then carries membrane force.
    let mut m = FrameModel3D::new();
    for (x, y, z) in [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 0.5, 0.0),
        (0.0, 0.5, 0.0),
        (1.5, 0.0, 0.5),
        (1.5, 0.5, 0.5),
    ] {
        m.add_node(x, y, z).unwrap();
    }
    m.add_shell_quad4([0, 1, 2, 3], steel(), 0.05).unwrap();
    m.add_shell_quad4([1, 4, 5, 2], steel(), 0.05).unwrap();
    m.fix_node(0).unwrap();
    m.fix_node(3).unwrap();
    let q = 1.0e4;
    m.add_shell_pressure(0, q).unwrap();
    m.add_shell_pressure(1, q).unwrap();

    let r = m.solve().unwrap();
    let stresses = m.shell_stresses(&r).unwrap();
    assert_eq!(stresses.len(), 2);

    let membrane = stresses
        .iter()
        .flat_map(|s| s.membrane.iter())
        .map(|s| s.von_mises())
        .fold(0.0_f64, f64::max);
    let bending = stresses
        .iter()
        .flat_map(|s| s.bending.iter())
        .map(|b| b.mx.abs().max(b.my.abs()).max(b.mxy.abs()))
        .fold(0.0_f64, f64::max);
    println!("folded plate: max membrane von Mises {membrane:.6e} Pa, max |M| {bending:.6e} N·m/m");
    assert!(
        membrane > 1e-4 * q,
        "expected membrane action in the fold, got {membrane:.3e} Pa"
    );
    assert!(
        bending > 1e-8,
        "expected plate bending, got {bending:.3e} N·m/m"
    );

    // The inclined panel's load really follows its own normal: the resultant
    // has a global-X component and equals q·A·n (n_x = −1/√2).
    let coords = {
        let s = *m.shell(1).unwrap();
        let mut c = [[0.0_f64; 3]; 4];
        for (i, &n) in s.nodes.iter().enumerate() {
            let p = m.node(n).unwrap();
            c[i] = [p.x(), p.y(), p.z()];
        }
        c
    };
    let f = element_pressure_load(&coords, q).unwrap();
    let total = translational_resultant(&f);
    let n_raw = cross(sub(coords[2], coords[0]), sub(coords[3], coords[0]));
    let n = [
        n_raw[0] / norm(n_raw),
        n_raw[1] / norm(n_raw),
        n_raw[2] / norm(n_raw),
    ];
    // Parallelogram: |d2 × d3| is the area (d2, d3 are the two diagonals).
    let area = norm(n_raw);
    assert!((n[0].abs() - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12);
    assert!(
        total[0].abs() > 0.5 * q * area,
        "load must have a global-X part"
    );
    for k in 0..3 {
        assert!(
            (total[k] - q * area * n[k]).abs() <= 1e-12 * q * area,
            "Σf[{k}] = {:.17e}, q·A·n = {:.17e}",
            total[k],
            q * area * n[k]
        );
    }
    println!(
        "inclined panel n = [{:.3}, {:.3}, {:.3}], Σf = [{:.4e}, {:.4e}, {:.4e}]",
        n[0], n[1], n[2], total[0], total[1], total[2]
    );
}

// ---------------------------------------------------------------------------
// 10. Regression: nothing changes without shell loads
// ---------------------------------------------------------------------------

// Captured at HEAD `3e79338` (see `tests/mixed_shell_frame.rs`), reproduced
// verbatim to prove this stage left frame-only results bit-identical.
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

#[test]
fn no_pressure_regressions() {
    // (a) frame-only, no shell loads: bit-identical to the captured values.
    let mut model = FrameModel3D::new();
    let n0 = model.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = model.add_node(1.0, 0.0, 0.0).unwrap();
    model
        .add_member(n0, n1, section(), [0.0, 1.0, 0.0])
        .unwrap();
    model.fix_node(n0).unwrap();
    model
        .add_nodal_load(n1, 0.0, 1e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    assert!(model.shell_loads().is_empty());
    let r = model.solve().unwrap();
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&r.displacements), CANT_U.to_vec(), "cantilever u");
    assert_eq!(bits(&r.reactions), CANT_R.to_vec(), "cantilever R");
    assert_eq!(
        bits(
            &r.member_end_forces
                .iter()
                .flatten()
                .copied()
                .collect::<Vec<_>>()
        ),
        CANT_F.to_vec(),
        "cantilever end forces"
    );

    // (b) a shells-only model with a nodal load and **no** pressure still
    // reproduces `ShellModel` (the B4a-1 result is unchanged).
    let (n, t) = (2usize, 0.1_f64);
    let mut frame = square_plate(n, 1.0, t);
    let mut shell = ShellModel::new();
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (i as f64 / n as f64, j as f64 / n as f64);
            shell.add_node(x, y, 0.0).unwrap();
        }
    }
    for j in 0..n {
        for i in 0..n {
            shell
                .add_quad4(
                    [
                        j * (n + 1) + i,
                        j * (n + 1) + i + 1,
                        (j + 1) * (n + 1) + i + 1,
                        (j + 1) * (n + 1) + i,
                    ],
                    steel(),
                    t,
                )
                .unwrap();
        }
    }
    let centre = n / 2 * (n + 1) + n / 2;
    for j in 0..=n {
        for i in 0..=n {
            if i == 0 || i == n || j == 0 || j == n {
                let node = j * (n + 1) + i;
                frame.fix_node(node).unwrap();
                shell.fix(node, [true; 6]).unwrap();
            }
        }
    }
    frame
        .add_nodal_load(centre, 250.0, 0.0, -1000.0, 0.0, 0.0, 0.0)
        .unwrap();
    shell
        .nodal_load(centre, [250.0, 0.0, -1000.0, 0.0, 0.0, 0.0])
        .unwrap();

    let fr = frame.solve().unwrap();
    let sr = shell.solve().unwrap();
    let scale = max_abs(fr.displacements.iter().copied());
    assert!(scale > 0.0);
    for node in 0..frame.n_nodes() {
        for d in 0..6 {
            let a = fr.displacements[6 * node + d];
            let b = sr.displacements[node][d];
            assert!(
                (a - b).abs() <= 1e-12 * scale,
                "node {node} dof {d}: frame {a:.17e} vs shell model {b:.17e}"
            );
        }
    }
    println!("no-pressure shells-only model still matches ShellModel (|u| max {scale:.3e})");
}
