//! Flat shell element validation: patch tests, rigid-body modes, plate,
//! membrane and shell benchmarks, mixed beam + shell equilibrium.
//!
//! Run with `--nocapture` to see the error tables (also recorded in
//! `docs/shell-element-validation.md`).  References are literature values
//! and are never tuned; each assertion tolerance states what is claimed.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    Dof3D, FrameAnalysisResult3D, FrameModel3D, FrameSection3D, FrameSolver3D, Link3D, MassInput,
    ShellComponent, ShellElement3D, ShellFormulation, ShellLoadDir, coplanar_shell_groups,
    nodal_averaged_shell_results, nodal_averaged_shell_results_in,
};

use ShellFormulation::{Thick, Thin};

const DOFS: [Dof3D; 6] = [
    Dof3D::Ux,
    Dof3D::Uy,
    Dof3D::Uz,
    Dof3D::Rx,
    Dof3D::Ry,
    Dof3D::Rz,
];

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

fn fix(m: &mut FrameModel3D, n: usize, dofs: &[usize]) {
    for &d in dofs {
        m.fix_dof(n, DOFS[d], 0.0).unwrap();
    }
}

/// Shell with local x along global X (projected) so that local result
/// components are comparable across elements.
fn shell(
    nodes: &[usize],
    t: f64,
    e: f64,
    nu: f64,
    rho: f64,
    f: ShellFormulation,
) -> ShellElement3D {
    shell_raw(nodes, t, e, nu, rho, f)
        .with_local_x([1.0, 0.0, 0.0])
        .unwrap()
}

fn shell_raw(
    nodes: &[usize],
    t: f64,
    e: f64,
    nu: f64,
    rho: f64,
    f: ShellFormulation,
) -> ShellElement3D {
    match nodes.len() {
        4 => ShellElement3D::quad([nodes[0], nodes[1], nodes[2], nodes[3]], t, e, nu, rho, f)
            .unwrap(),
        3 => ShellElement3D::tri([nodes[0], nodes[1], nodes[2]], t, e, nu, rho, f).unwrap(),
        _ => unreachable!(),
    }
}

/// Add quads (or two triangles per quad) over a structured grid of node
/// ids `g[i][j]`; returns shell indices.
#[allow(clippy::too_many_arguments)]
fn mesh_grid(
    m: &mut FrameModel3D,
    g: &[Vec<usize>],
    t: f64,
    e: f64,
    nu: f64,
    rho: f64,
    f: ShellFormulation,
    tri: bool,
) -> Vec<usize> {
    let mut out = Vec::new();
    for i in 0..g.len() - 1 {
        for j in 0..g[0].len() - 1 {
            let (a, b, c, d) = (g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]);
            if tri {
                // alternate diagonals for a symmetric-ish pattern
                if (i + j) % 2 == 0 {
                    out.push(m.add_shell(shell(&[a, b, c], t, e, nu, rho, f)).unwrap());
                    out.push(m.add_shell(shell(&[a, c, d], t, e, nu, rho, f)).unwrap());
                } else {
                    out.push(m.add_shell(shell(&[a, b, d], t, e, nu, rho, f)).unwrap());
                    out.push(m.add_shell(shell(&[b, c, d], t, e, nu, rho, f)).unwrap());
                }
            } else {
                out.push(m.add_shell(shell(&[a, b, c, d], t, e, nu, rho, f)).unwrap());
            }
        }
    }
    out
}

/// Σ(R + F + spring forces) forces and moments about the origin, relative
/// to Σ(|F| + |R|).  Ground springs are not reported as reactions by the
/// solver (their DOFs stay free), so their forces `−k·u` are added here
/// (springs on nodes without local axes only).
fn equilibrium_error(solver: &FrameSolver3D, r: &FrameAnalysisResult3D) -> f64 {
    let mut f = solver.load_vector_global();
    for sp in solver.model().springs() {
        assert!(solver.model().node_axes(sp.node).is_none());
        for a in 0..6 {
            for c in 0..6 {
                f[6 * sp.node + a] -= sp.k[a][c] * r.displacements[6 * sp.node + c];
            }
        }
    }
    let mut s = [0.0f64; 6];
    let mut scale = 0.0f64;
    for n in 0..r.n_nodes {
        let p = r.node_coords[n];
        let p = [p.0, p.1, p.2];
        let mut fr = [0.0; 6];
        for d in 0..6 {
            fr[d] = f[6 * n + d] + r.reactions[6 * n + d];
            scale += f[6 * n + d].abs() + r.reactions[6 * n + d].abs();
        }
        let mom = [
            p[1] * fr[2] - p[2] * fr[1],
            p[2] * fr[0] - p[0] * fr[2],
            p[0] * fr[1] - p[1] * fr[0],
        ];
        for d in 0..3 {
            s[d] += fr[d];
            s[3 + d] += fr[3 + d] + mom[d];
        }
    }
    let lmax = r
        .node_coords
        .iter()
        .map(|p| p.0.abs().max(p.1.abs()).max(p.2.abs()))
        .fold(1.0f64, f64::max);
    let force = s[..3].iter().map(|v| v.abs()).fold(0.0, f64::max);
    let mom = s[3..].iter().map(|v| v.abs()).fold(0.0, f64::max) / lmax;
    force.max(mom) / scale.max(1e-300)
}

fn solve(m: &FrameModel3D) -> (FrameAnalysisResult3D, f64) {
    let s = FrameSolver3D::from_model(m).unwrap();
    let r = s.solve().unwrap();
    let e = equilibrium_error(&s, &r);
    (r, e)
}

fn pct(v: f64, r: f64) -> f64 {
    100.0 * (v - r) / r
}

/// Cyclic Jacobi eigenvalues of a symmetric matrix.
fn eigenvalues(mut a: Vec<Vec<f64>>) -> Vec<f64> {
    let n = a.len();
    for _ in 0..200 {
        let mut off = 0.0;
        for i in 0..n {
            for j in i + 1..n {
                off += a[i][j] * a[i][j];
            }
        }
        if off < 1e-30 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let th = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = th.signum() / (th.abs() + (th * th + 1.0).sqrt());
                let t = if th == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
            }
        }
    }
    let mut v: Vec<f64> = (0..n).map(|i| a[i][i]).collect();
    v.sort_by(|x, y| x.abs().partial_cmp(&y.abs()).unwrap());
    v
}

// ---------------------------------------------------------------------------
// (0) element sanity: rigid-body modes, validation, mass, transformation
// ---------------------------------------------------------------------------

#[test]
fn free_element_has_exactly_six_zero_eigenvalues() {
    // Distorted, tilted facets in 3-D.
    let rot = |p: [f64; 3]| -> [f64; 3] {
        let (a, b) = (0.4f64, 0.7f64);
        let (ca, sa, cb, sb) = (a.cos(), a.sin(), b.cos(), b.sin());
        let q = [p[0], ca * p[1] - sa * p[2], sa * p[1] + ca * p[2]];
        [cb * q[0] + sb * q[2], q[1], -sb * q[0] + cb * q[2]]
    };
    let quad = [
        [0.0, 0.0, 0.0],
        [2.0, 0.3, 0.0],
        [2.4, 1.7, 0.0],
        [-0.2, 1.2, 0.0],
    ]
    .map(rot);
    let tri = [[0.0, 0.0, 0.0], [2.0, 0.3, 0.0], [0.6, 1.5, 0.0]].map(rot);
    println!("\nRigid-body modes (free element, eigenvalues of K / max eig)");
    println!("| element | formulation | zero eigenvalues | 7th / max |");
    println!("|---|---|---|---|");
    for (name, coords) in [("quad", &quad[..]), ("tri", &tri[..])] {
        for f in [Thin, Thick] {
            for t in [0.01, 0.2] {
                let nodes: Vec<usize> = (0..coords.len()).collect();
                let el = shell(&nodes, t, 2.1e11, 0.3, 0.0, f);
                let k = el.global_stiffness(coords).unwrap();
                let ev = eigenvalues(k.clone());
                let max = ev.iter().fold(0.0f64, |a, b| a.max(b.abs()));
                let zeros = ev.iter().filter(|v| v.abs() < 1e-10 * max).count();
                println!(
                    "| {name} t={t} | {f:?} | {zeros} | {:.3e} |",
                    ev[6].abs() / max
                );
                assert_eq!(zeros, 6, "{name} {f:?} t={t}: {:?}", &ev[..8]);
                assert!(ev.iter().all(|v| *v > -1e-10 * max), "negative eigenvalue");
                // Rigid-body vectors are in the kernel.
                for mode in 0..6 {
                    let mut u = vec![0.0; 6 * coords.len()];
                    for (i, p) in coords.iter().enumerate() {
                        if mode < 3 {
                            u[6 * i + mode] = 1.0;
                        } else {
                            let w = [
                                (mode == 3) as u8 as f64,
                                (mode == 4) as u8 as f64,
                                (mode == 5) as u8 as f64,
                            ];
                            u[6 * i] = w[1] * p[2] - w[2] * p[1];
                            u[6 * i + 1] = w[2] * p[0] - w[0] * p[2];
                            u[6 * i + 2] = w[0] * p[1] - w[1] * p[0];
                            u[6 * i + 3..6 * i + 6].copy_from_slice(&w);
                        }
                    }
                    let ku: f64 = k
                        .iter()
                        .map(|row| row.iter().zip(&u).map(|(a, b)| a * b).sum::<f64>().abs())
                        .fold(0.0, f64::max);
                    assert!(ku < 1e-9 * max, "{name} {f:?} mode {mode}: |K r| = {ku:e}");
                }
            }
        }
    }
}

#[test]
fn validation_rejects_bad_input() {
    assert!(ShellElement3D::quad([0, 1, 2, 3], 0.0, 1.0, 0.3, 0.0, Thin).is_err());
    assert!(ShellElement3D::quad([0, 1, 2, 3], 0.1, 1.0, 0.5, 0.0, Thin).is_err());
    assert!(ShellElement3D::quad([0, 1, 2, 3], 0.1, 1.0, -0.1, 0.0, Thin).is_err());
    assert!(ShellElement3D::quad([0, 1, 2, 2], 0.1, 1.0, 0.3, 0.0, Thin).is_err());
    assert!(ShellElement3D::tri([0, 1, 2], 0.1, -1.0, 0.3, 0.0, Thin).is_err());
    let el = ShellElement3D::quad([0, 1, 2, 3], 0.1, 1.0, 0.3, 0.0, Thin).unwrap();
    assert!(el.clone().with_drilling_factor(0.0).is_err());
    let mut m = FrameModel3D::new();
    for p in [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [0.0, 1.0]] {
        m.add_node(p[0], p[1], 0.0).unwrap();
    }
    // collinear first three nodes → degenerate / non-convex
    assert!(m.add_shell(el.clone()).is_err());
    assert!(
        m.add_shell(ShellElement3D::quad([0, 1, 2, 9], 0.1, 1.0, 0.3, 0.0, Thin).unwrap())
            .is_err()
    );
    // clockwise quad is rejected? No: the normal follows node order, so a
    // clockwise quad is a valid quad facing −Z.
    let mut m2 = FrameModel3D::new();
    for p in [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]] {
        m2.add_node(p[0], p[1], 0.0).unwrap();
    }
    let i = m2.add_shell(el.clone()).unwrap();
    assert!((m2.shell_geometry(i).unwrap().axes[2][2] + 1.0).abs() < 1e-12);
    // non-convex (dart) quad
    let mut m3 = FrameModel3D::new();
    for p in [[0.0, 0.0], [2.0, 0.0], [0.5, 0.5], [0.0, 2.0]] {
        m3.add_node(p[0], p[1], 0.0).unwrap();
    }
    assert!(m3.add_shell(el).is_err());
    assert!(m3.add_shell_pressure(0, 1.0, ShellLoadDir::LocalZ).is_err());
}

#[test]
fn warpage_metric_and_mass() {
    let mut m = FrameModel3D::new();
    for p in [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.1],
        [0.0, 1.0, 0.0],
    ] {
        m.add_node(p[0], p[1], p[2]).unwrap();
    }
    let s = m
        .add_shell(ShellElement3D::quad([0, 1, 2, 3], 0.2, 3e10, 0.2, 2500.0, Thick).unwrap())
        .unwrap();
    let g = m.shell_geometry(s).unwrap();
    assert!(
        (g.warpage - 0.025 / g.area.sqrt()).abs() < 1e-3,
        "{}",
        g.warpage
    );
    for consistent in [false, true] {
        let mm = m
            .mass_matrix(&MassInput {
                consistent,
                directions: [true; 3],
                ..Default::default()
            })
            .unwrap();
        let ones: Vec<f64> = (0..24)
            .map(|i| if i % 6 == 2 { 1.0 } else { 0.0 })
            .collect();
        let total: f64 = mm.matvec(&ones).iter().zip(&ones).map(|(a, b)| a * b).sum();
        let expect = 2500.0 * 0.2 * g.area;
        assert!(
            (total - expect).abs() < 1e-9 * expect,
            "{total} vs {expect}"
        );
    }
}

// ---------------------------------------------------------------------------
// (a) patch tests (MacNeal & Harder 1985 patch, 0.24 × 0.12)
// ---------------------------------------------------------------------------

fn patch_model(f: ShellFormulation, tri: bool) -> (FrameModel3D, Vec<usize>) {
    let mut m = FrameModel3D::new();
    let pts = [
        [0.0, 0.0],
        [0.24, 0.0],
        [0.24, 0.12],
        [0.0, 0.12],
        [0.04, 0.02],
        [0.18, 0.03],
        [0.16, 0.08],
        [0.08, 0.08],
    ];
    for p in pts {
        m.add_node(p[0], p[1], 0.0).unwrap();
    }
    let quads = [
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
        [4, 5, 6, 7],
    ];
    for q in quads {
        if tri {
            m.add_shell(shell(&[q[0], q[1], q[2]], 0.001, 1e6, 0.25, 0.0, f))
                .unwrap();
            m.add_shell(shell(&[q[0], q[2], q[3]], 0.001, 1e6, 0.25, 0.0, f))
                .unwrap();
        } else {
            m.add_shell(shell(&q, 0.001, 1e6, 0.25, 0.0, f)).unwrap();
        }
    }
    (m, vec![4, 5, 6, 7])
}

#[test]
fn membrane_constant_stress_patch_is_exact() {
    println!("\nMembrane patch test (u = 1e-3(x + y/2), v = 1e-3(y + x/2))");
    println!("| mesh | formulation | max interior disp error | max N error (rel) |");
    println!("|---|---|---|---|");
    for tri in [false, true] {
        for f in [Thin, Thick] {
            for alpha in [1.0, 1e-3] {
                let (mut m, interior) = patch_model(f, tri);
                let exact = |x: f64, y: f64| [1e-3 * (x + y / 2.0), 1e-3 * (y + x / 2.0)];
                for n in 0..4 {
                    let p = m.node(n).unwrap().coords();
                    let u = exact(p.0, p.1);
                    m.fix_dof(n, Dof3D::Ux, u[0]).unwrap();
                    m.fix_dof(n, Dof3D::Uy, u[1]).unwrap();
                    fix(&mut m, n, &[2, 3, 4, 5]);
                }
                for &n in &interior {
                    fix(&mut m, n, &[2, 3, 4]);
                }
                if alpha != 1.0 {
                    // rebuild with a different drilling factor
                    let mut m2 = FrameModel3D::new();
                    for n in 0..m.n_nodes() {
                        let p = m.node(n).unwrap().coords();
                        m2.add_node(p.0, p.1, p.2).unwrap();
                    }
                    for s in m.shells() {
                        m2.add_shell(s.clone().with_drilling_factor(alpha).unwrap())
                            .unwrap();
                    }
                    for n in 0..4 {
                        let p = m.node(n).unwrap().coords();
                        let u = exact(p.0, p.1);
                        m2.fix_dof(n, Dof3D::Ux, u[0]).unwrap();
                        m2.fix_dof(n, Dof3D::Uy, u[1]).unwrap();
                        fix(&mut m2, n, &[2, 3, 4, 5]);
                    }
                    for &n in &interior {
                        fix(&mut m2, n, &[2, 3, 4]);
                    }
                    m = m2;
                }
                let (r, eq) = solve(&m);
                let mut derr = 0.0f64;
                for &n in &interior {
                    let p = m.node(n).unwrap().coords();
                    let u = exact(p.0, p.1);
                    derr = derr.max((r.displacements[6 * n] - u[0]).abs() / 1e-3);
                    derr = derr.max((r.displacements[6 * n + 1] - u[1]).abs() / 1e-3);
                    derr = derr.max(r.displacements[6 * n + 5].abs() / 1e-3);
                }
                let t = 0.001;
                let c = 1e6 / (1.0 - 0.0625);
                let nx = c * (1e-3 + 0.25e-3) * t;
                let nxy = 1e6 / 2.5 * 1e-3 * t;
                let mut serr = 0.0f64;
                for s in &r.shell_results {
                    for p in s.at_nodes.iter().chain(std::iter::once(&s.at_centroid)) {
                        let q = p.resultants;
                        serr = serr
                            .max((q.nx - nx).abs() / nx)
                            .max((q.ny - nx).abs() / nx)
                            .max((q.nxy - nxy).abs() / nx)
                            .max(q.mx.abs() / (nx * t));
                    }
                }
                println!(
                    "| {} α={alpha} | {f:?} | {derr:.1e} | {serr:.1e} |",
                    if tri { "10 tri" } else { "5 quad" }
                );
                assert!(
                    derr < 1e-9 && serr < 1e-9,
                    "tri={tri} {f:?}: {derr:e} {serr:e} {:?}",
                    r.shell_results[0].at_centroid.resultants
                );
                assert!(eq < 1e-9);
            }
        }
    }
}

#[test]
fn plate_constant_curvature_patch_is_exact() {
    println!("\nPlate patch test (w = 1e-3(x² + xy + y²)/2)");
    println!(
        "| mesh | formulation | max interior w/θ error (rel) | max M error (rel) | max |Q| / (D·1e-3) |"
    );
    println!("|---|---|---|---|---|");
    let (e, nu, t) = (1e6, 0.25, 0.001);
    let d = e * t * t * t / (12.0 * (1.0 - nu * nu));
    for tri in [false, true] {
        for f in [Thin, Thick] {
            let (mut m, interior) = patch_model(f, tri);
            let exact = |x: f64, y: f64| {
                [
                    1e-3 * (x * x + x * y + y * y) / 2.0,
                    1e-3 * (x + 2.0 * y) / 2.0,
                    -1e-3 * (2.0 * x + y) / 2.0,
                ]
            };
            for n in 0..4 {
                let p = m.node(n).unwrap().coords();
                let w = exact(p.0, p.1);
                m.fix_dof(n, Dof3D::Uz, w[0]).unwrap();
                m.fix_dof(n, Dof3D::Rx, w[1]).unwrap();
                m.fix_dof(n, Dof3D::Ry, w[2]).unwrap();
                fix(&mut m, n, &[0, 1, 5]);
            }
            for &n in &interior {
                fix(&mut m, n, &[0, 1, 5]);
            }
            let (r, eq) = solve(&m);
            let mut derr = 0.0f64;
            for &n in &interior {
                let p = m.node(n).unwrap().coords();
                let w = exact(p.0, p.1);
                for k in 0..3 {
                    derr = derr.max((r.displacements[6 * n + 2 + k] - w[k]).abs() / 1e-4);
                }
            }
            let mx = -d * 1e-3 * (1.0 + nu);
            let mxy = -d * (1.0 - nu) / 2.0 * 1e-3;
            let mut merr = 0.0f64;
            let mut qmax = 0.0f64;
            for s in &r.shell_results {
                for p in s.at_nodes.iter().chain(std::iter::once(&s.at_centroid)) {
                    let q = p.resultants;
                    merr = merr
                        .max((q.mx - mx).abs() / mx.abs())
                        .max((q.my - mx).abs() / mx.abs())
                        .max((q.mxy - mxy).abs() / mx.abs());
                    qmax = qmax.max(q.qx.abs().max(q.qy.abs()) / (d * 1e-3));
                }
            }
            println!(
                "| {} | {f:?} | {derr:.1e} | {merr:.1e} | {qmax:.1e} |",
                if tri { "10 tri" } else { "5 quad" }
            );
            assert!(eq < 1e-9);
            assert!(
                derr < 1e-8 && merr < 1e-8,
                "tri={tri} {f:?}: {derr:e} {merr:e}"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// (b)–(d) square plates under uniform load (Timoshenko & Woinowsky-Krieger,
// ν = 0.3): SS w = 0.00406 qa⁴/D, Mx = 0.0479 qa²; clamped w = 0.00126 qa⁴/D,
// M centre 0.0231 qa², edge −0.0513 qa².
// ---------------------------------------------------------------------------

struct PlateOut {
    w: f64,
    m_centre: f64,
    m_edge: f64,
    eq: f64,
}

fn square_plate(
    n: usize,
    a_over_t: f64,
    f: ShellFormulation,
    clamped: bool,
    tri: bool,
) -> PlateOut {
    let (a, e, nu, q) = (1.0f64, 1e7, 0.3, 1.0);
    let t = a / a_over_t;
    let d = e * t.powi(3) / (12.0 * (1.0 - nu * nu));
    let mut m = FrameModel3D::new();
    let mut g = vec![vec![0usize; n + 1]; n + 1];
    for i in 0..=n {
        for j in 0..=n {
            g[i][j] = m
                .add_node(a * i as f64 / n as f64, a * j as f64 / n as f64, 0.0)
                .unwrap();
        }
    }
    let shells = mesh_grid(&mut m, &g, t, e, nu, 0.0, f, tri);
    for &s in &shells {
        m.add_shell_pressure(s, -q, ShellLoadDir::GlobalZ).unwrap();
    }
    for i in 0..=n {
        for j in 0..=n {
            if i == 0 || j == 0 || i == n || j == n {
                fix(&mut m, g[i][j], &[0, 1, 2, 5]);
                if clamped {
                    fix(&mut m, g[i][j], &[3, 4]);
                }
            }
        }
    }
    let (r, eq) = solve(&m);
    let c = g[n / 2][n / 2];
    let mx = nodal_averaged_shell_results(&r, ShellComponent::Mx);
    PlateOut {
        w: -r.displacements[6 * c + 2] / (q * a.powi(4) / d),
        // sagging (bottom tension) is negative in the shell convention
        m_centre: -mx[c] / (q * a * a),
        m_edge: -mx[g[0][n / 2]] / (q * a * a),
        eq,
    }
}

#[test]
fn simply_supported_plate_thin() {
    println!(
        "\n(b) SS square plate, uniform q, L/t = 100: w·D/(qa⁴) ref 0.00406, Mx/(qa²) ref 0.0479"
    );
    println!("| mesh | element | w coef | err % | Mx coef | err % | equilibrium |");
    println!("|---|---|---|---|---|---|---|");
    for (f, tri, name) in [
        (Thin, false, "DKQ"),
        (Thick, false, "MITC4"),
        (Thin, true, "DKT"),
        (Thick, true, "MITC3"),
    ] {
        let mut last = (0.0, 0.0);
        for n in [4, 8, 16] {
            let o = square_plate(n, 100.0, f, false, tri);
            println!(
                "| {n}×{n} | {name} | {:.6} | {:+.2} | {:.5} | {:+.2} | {:.1e} |",
                o.w,
                pct(o.w, 0.00406),
                o.m_centre,
                pct(o.m_centre, 0.0479),
                o.eq
            );
            assert!(o.eq < 1e-9);
            last = (o.w, o.m_centre);
        }
        // 16×16 claims (Thick at L/t = 100 includes ~0.3 % shear deflection;
        // MITC3 is known to converge slowly)
        let (tw, tm) = if name == "MITC3" {
            (3.0, 6.0)
        } else {
            (1.0, 1.5)
        };
        assert!(pct(last.0, 0.00406).abs() < tw, "{name} w {}", last.0);
        assert!(pct(last.1, 0.0479).abs() < tm, "{name} M {}", last.1);
    }
}

#[test]
fn clamped_plate_thin() {
    println!(
        "\n(c) Clamped square plate, L/t = 100: w ref 0.00126, M centre ref 0.0231, M edge ref −0.0513"
    );
    println!("| mesh | element | w coef | err % | M centre | err % | M edge | err % |");
    println!("|---|---|---|---|---|---|---|---|");
    for (f, tri, name) in [
        (Thin, false, "DKQ"),
        (Thick, false, "MITC4"),
        (Thin, true, "DKT"),
        (Thick, true, "MITC3"),
    ] {
        let mut last = PlateOut {
            w: 0.0,
            m_centre: 0.0,
            m_edge: 0.0,
            eq: 0.0,
        };
        for n in [4, 8, 16] {
            let o = square_plate(n, 100.0, f, true, tri);
            println!(
                "| {n}×{n} | {name} | {:.6} | {:+.2} | {:.5} | {:+.2} | {:.5} | {:+.2} |",
                o.w,
                pct(o.w, 0.00126),
                o.m_centre,
                pct(o.m_centre, 0.0231),
                o.m_edge,
                pct(o.m_edge, -0.0513)
            );
            assert!(o.eq < 1e-9);
            last = o;
        }
        let (tw, tm) = if name == "MITC3" {
            (5.0, 8.0)
        } else {
            (2.0, 3.0)
        };
        assert!(pct(last.w, 0.00126).abs() < tw, "{name} w {}", last.w);
        assert!(
            pct(last.m_centre, 0.0231).abs() < tm,
            "{name} Mc {}",
            last.m_centre
        );
        // The edge moment is a Gauss-point extrapolation.  DK elements have
        // linear curvature and capture it; MITC elements have curvature
        // constant across the element normal to the edge, so their edge
        // value is the moment ~h/2 inside the edge (O(h) convergence) — only
        // monotone improvement is claimed for them.
        if name.starts_with("DK") {
            assert!(
                pct(last.m_edge, -0.0513).abs() < 3.0,
                "{name} Me {}",
                last.m_edge
            );
        } else {
            assert!(
                pct(last.m_edge, -0.0513).abs() < 40.0,
                "{name} Me {}",
                last.m_edge
            );
        }
    }
}

#[test]
fn thick_formulation_does_not_shear_lock() {
    println!(
        "\n(d) Shear locking: SS plate, L/t = 1000, Thick (MITC) vs Thin (DK) and Kirchhoff 0.00406"
    );
    println!("| mesh | element | w coef | vs Kirchhoff % | vs DK same mesh % |");
    println!("|---|---|---|---|---|");
    for tri in [false, true] {
        for n in [4, 8, 16] {
            let thick = square_plate(n, 1000.0, Thick, false, tri);
            let thin = square_plate(n, 1000.0, Thin, false, tri);
            let name = if tri { "MITC3" } else { "MITC4" };
            println!(
                "| {n}×{n} | {name} | {:.6} | {:+.2} | {:+.2} |",
                thick.w,
                pct(thick.w, 0.00406),
                pct(thick.w, thin.w)
            );
            if n == 16 {
                let tol = if tri { 5.0 } else { 2.0 };
                assert!(
                    pct(thick.w, 0.00406).abs() < tol,
                    "{name} locks: {}",
                    thick.w
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// (e) in-plane bending: slender cantilever and Cook's membrane
// ---------------------------------------------------------------------------

/// Membrane-only model on a mapped grid; out-of-plane DOFs restrained.
fn membrane_grid(
    nx: usize,
    ny: usize,
    corner: impl Fn(f64, f64) -> (f64, f64),
    t: f64,
    e: f64,
    nu: f64,
) -> (FrameModel3D, Vec<Vec<usize>>) {
    let mut m = FrameModel3D::new();
    let mut g = vec![vec![0usize; ny + 1]; nx + 1];
    for i in 0..=nx {
        for j in 0..=ny {
            let (x, y) = corner(i as f64 / nx as f64, j as f64 / ny as f64);
            g[i][j] = m.add_node(x, y, 0.0).unwrap();
            fix(&mut m, g[i][j], &[2, 3, 4]);
        }
    }
    mesh_grid(&mut m, &g, t, e, nu, 0.0, Thin, false);
    (m, g)
}

#[test]
fn cantilever_membrane_and_cook() {
    // Slender cantilever L = 10, h = 1, t = 0.1, E = 1e7, ν = 0.25, tip
    // shear P = 1 (consistent edge distribution, end x = 0 fully fixed).
    // Reference: Timoshenko beam  δ = PL³/(3EI) + PL/(κGA), κ = 5/6.
    let (l, h, t, e, nu, p) = (10.0f64, 1.0, 0.1, 1e7, 0.25, 1.0);
    let iz = t * h * h * h / 12.0;
    let g_mod = e / (2.0 * (1.0 + nu));
    let reference = p * l.powi(3) / (3.0 * e * iz) + p * l / (5.0 / 6.0 * g_mod * h * t);
    println!(
        "\n(e1) Slender cantilever, in-plane tip shear: ref (Timoshenko beam) δ = {reference:.6e}"
    );
    println!("| mesh | drilling α | tip δ | err % | equilibrium |");
    println!("|---|---|---|---|---|");
    for alpha in [1.0, 1e-2] {
        for (nx, ny) in [(10, 1), (20, 2), (40, 4)] {
            let (mut m, g) = membrane_grid(nx, ny, |u, v| (l * u, h * v), t, e, nu);
            if alpha != 1.0 {
                let mut m2 = FrameModel3D::new();
                for n in 0..m.n_nodes() {
                    let c = m.node(n).unwrap().coords();
                    m2.add_node(c.0, c.1, c.2).unwrap();
                    fix(&mut m2, n, &[2, 3, 4]);
                }
                for s in m.shells() {
                    m2.add_shell(s.clone().with_drilling_factor(alpha).unwrap())
                        .unwrap();
                }
                m = m2;
            }
            for j in 0..=ny {
                fix(&mut m, g[0][j], &[0, 1, 5]);
                let w = if j == 0 || j == ny { 0.5 } else { 1.0 } / ny as f64;
                m.add_nodal_load(g[nx][j], 0.0, p * w, 0.0, 0.0, 0.0, 0.0)
                    .unwrap();
            }
            let (r, eq) = solve(&m);
            let d: f64 = (0..=ny)
                .map(|j| r.displacements[6 * g[nx][j] + 1])
                .sum::<f64>()
                / (ny + 1) as f64;
            println!(
                "| {nx}×{ny} | {alpha} | {d:.6e} | {:+.2} | {eq:.1e} |",
                pct(d, reference)
            );
            assert!(eq < 1e-9);
            if alpha == 1.0 && nx == 40 {
                assert!(pct(d, reference).abs() < 3.0, "{d}");
            }
        }
    }

    // Cook's membrane: E = 1, ν = 1/3, t = 1, F = 1 shear on the right
    // edge; reference vertical displacement at C = (48, 52), the mid-point
    // of the loaded edge: 23.96 (literature fine-mesh value, band
    // 23.90–23.96; not re-derived here).
    println!("\n(e2) Cook's membrane, ref v_C(48, 52) = 23.96");
    println!("| mesh | v_C | err % | equilibrium |");
    println!("|---|---|---|---|");
    let mut last = 0.0;
    for n in [2, 4, 8, 16, 32] {
        let map = |u: f64, v: f64| {
            let x = 48.0 * u;
            let y0 = 44.0 * u;
            let y1 = 44.0 + 16.0 * u;
            (x, y0 + (y1 - y0) * v)
        };
        let (mut m, g) = membrane_grid(n, n, map, 1.0, 1.0, 1.0 / 3.0);
        for j in 0..=n {
            fix(&mut m, g[0][j], &[0, 1, 5]);
            let w = if j == 0 || j == n { 0.5 } else { 1.0 } / n as f64;
            m.add_nodal_load(g[n][j], 0.0, w, 0.0, 0.0, 0.0, 0.0)
                .unwrap();
        }
        let (r, eq) = solve(&m);
        let v = r.displacements[6 * g[n][n / 2] + 1];
        println!("| {n}×{n} | {v:.4} | {:+.2} | {eq:.1e} |", pct(v, 23.96));
        assert!(eq < 1e-9);
        last = v;
    }
    assert!(pct(last, 23.96).abs() < 1.0, "Cook 32×32: {last}");
}

// ---------------------------------------------------------------------------
// (f) Scordelis–Lo roof, (g) pinched cylinder with diaphragms
// (MacNeal & Harder 1985 standard set; references as published there)
// ---------------------------------------------------------------------------

/// Cylindrical panel: axis X, `y = R sinφ`, `z = R cosφ`; grid `g[i][j]`
/// over `x ∈ [0, len]`, `φ ∈ [0, phi]` (outward normals).
#[allow(clippy::too_many_arguments)]
fn cylinder_panel(
    n: usize,
    r: f64,
    len: f64,
    phi: f64,
    t: f64,
    e: f64,
    nu: f64,
    rho: f64,
    f: ShellFormulation,
) -> (FrameModel3D, Vec<Vec<usize>>, Vec<usize>) {
    let mut m = FrameModel3D::new();
    let mut g = vec![vec![0usize; n + 1]; n + 1];
    for i in 0..=n {
        for j in 0..=n {
            let a = phi * j as f64 / n as f64;
            g[i][j] = m
                .add_node(len * i as f64 / n as f64, r * a.sin(), r * a.cos())
                .unwrap();
        }
    }
    let shells = mesh_grid(&mut m, &g, t, e, nu, rho, f, false);
    (m, g, shells)
}

#[test]
fn scordelis_lo_roof() {
    // R = 25, L = 50, t = 0.25, E = 4.32e8, ν = 0, gravity 90 / area,
    // 40° half-angle; quarter model, diaphragm ends u_y = u_z = 0.
    // Reference vertical midside free-edge displacement 0.3024.
    println!("\n(f) Scordelis–Lo roof (quarter, N×N), ref |u_z| = 0.3024");
    println!("| mesh | element | u_z | err % | equilibrium |");
    println!("|---|---|---|---|---|");
    for (f, name) in [(Thin, "DKQ+Allman"), (Thick, "MITC4+Allman")] {
        let mut last = 0.0;
        for n in [4, 8, 16] {
            let (mut m, g, _) = cylinder_panel(
                n,
                25.0,
                25.0,
                40f64.to_radians(),
                0.25,
                4.32e8,
                0.0,
                360.0,
                f,
            );
            m.add_shell_self_weight([0.0, 0.0, -1.0]).unwrap(); // ρ t g = 360·0.25·1 = 90
            for j in 0..=n {
                fix(&mut m, g[0][j], &[1, 2]); // diaphragm
                fix(&mut m, g[n][j], &[0, 4, 5]); // symmetry x = L/2
            }
            for i in 0..=n {
                fix(&mut m, g[i][0], &[1, 3, 5]); // symmetry φ = 0
            }
            let (r, eq) = solve(&m);
            let uz = r.displacements[6 * g[n][n] + 2];
            println!(
                "| {n}×{n} | {name} | {uz:.5} | {:+.2} | {eq:.1e} |",
                pct(-uz, 0.3024)
            );
            assert!(eq < 1e-9);
            last = -uz;
        }
        assert!(pct(last, 0.3024).abs() < 3.0, "{name}: {last}");
    }
}

#[test]
fn pinched_cylinder_with_diaphragms() {
    // R = 300, L = 600, t = 3, E = 3e6, ν = 0.3, P = 1; one-eighth model;
    // reference radial displacement under the load 1.8248e-5.
    println!("\n(g) Pinched cylinder with diaphragms (1/8, N×N), ref 1.8248e-5");
    println!("| mesh | element | w under load | err % | equilibrium |");
    println!("|---|---|---|---|---|");
    for (f, name) in [(Thin, "DKQ+Allman"), (Thick, "MITC4+Allman")] {
        let mut res = Vec::new();
        for n in [4, 8, 16, 32] {
            let (mut m, g, _) =
                cylinder_panel(n, 300.0, 300.0, 90f64.to_radians(), 3.0, 3e6, 0.3, 0.0, f);
            for j in 0..=n {
                fix(&mut m, g[0][j], &[1, 2]); // diaphragm end
                fix(&mut m, g[n][j], &[0, 4, 5]); // symmetry x = L/2
            }
            for i in 0..=n {
                fix(&mut m, g[i][0], &[1, 3, 5]); // symmetry y = 0
                fix(&mut m, g[i][n], &[2, 3, 4]); // symmetry z = 0
            }
            m.add_nodal_load(g[n][0], 0.0, 0.0, -0.25, 0.0, 0.0, 0.0)
                .unwrap();
            let (r, eq) = solve(&m);
            let w = -r.displacements[6 * g[n][0] + 2];
            println!(
                "| {n}×{n} | {name} | {w:.5e} | {:+.2} | {eq:.1e} |",
                pct(w, 1.8248e-5)
            );
            assert!(eq < 1e-9);
            res.push(w);
        }
        // Converging (error 32×32 < error 8×8); 32×32 claimed within 5 %.
        assert!(
            pct(res[3], 1.8248e-5).abs() < pct(res[1], 1.8248e-5).abs(),
            "{name}: {res:?}"
        );
        assert!(pct(res[3], 1.8248e-5).abs() < 5.0, "{name}: {res:?}");
    }
}

// ---------------------------------------------------------------------------
// (h) mixed beam + shell, node local axes, rigid link — equilibrium
// ---------------------------------------------------------------------------

#[test]
fn mixed_beam_shell_equilibrium() {
    println!("\n(h) Mixed beam + shell (4×2 plate, edge beam, rigid link, skewed support)");
    for f in [Thin, Thick] {
        let mut m = FrameModel3D::new();
        let (nx, ny) = (4, 2);
        let mut g = vec![vec![0usize; ny + 1]; nx + 1];
        for i in 0..=nx {
            for j in 0..=ny {
                g[i][j] = m
                    .add_node(2.0 * i as f64 / nx as f64, j as f64 / ny as f64, 0.0)
                    .unwrap();
            }
        }
        let shells = mesh_grid(&mut m, &g, 0.15, 3e10, 0.2, 2500.0, f, false);
        // plus a triangle cantilevering off the far edge
        let tip = m.add_node(2.5, 0.5, 0.0).unwrap();
        let tri = m
            .add_shell(shell(
                &[g[nx][0], tip, g[nx][1]],
                0.15,
                3e10,
                0.2,
                2500.0,
                f,
            ))
            .unwrap();
        m.add_shell_pressure(tri, -1e3, ShellLoadDir::GlobalZ)
            .unwrap();
        let sec = FrameSection3D::new(2e11, 8e10, 1e-2, 2e-5, 3e-5, 1e-6).unwrap();
        for i in 0..nx {
            let mi = m
                .add_member(g[i][0], g[i + 1][0], sec, [0.0, 0.0, 1.0])
                .unwrap();
            m.add_uniform_z(mi, -3e3).unwrap();
        }
        // rigid link to a column-head node above the centre
        let top = m.add_node(1.0, 0.5, 0.8).unwrap();
        m.add_link(Link3D::Rigid {
            master: g[2][1],
            slave: top,
            dofs: [true; 6],
        })
        .unwrap();
        m.add_nodal_load(top, 2e3, -1e3, -5e3, 300.0, 0.0, 100.0)
            .unwrap();
        for &s in &shells {
            m.add_shell_pressure(s, -2e3, ShellLoadDir::LocalZ).unwrap();
        }
        m.add_shell_pressure(shells[0], 500.0, ShellLoadDir::GlobalX)
            .unwrap();
        m.add_shell_pressure(shells[1], 700.0, ShellLoadDir::ProjectedGlobalZ)
            .unwrap();
        m.add_shell_self_weight([0.0, 0.0, -9.81]).unwrap();
        // supports: corners pinned, one corner on skewed local axes
        let s = 0.5f64.sqrt();
        m.set_node_axes(g[nx][ny], [[s, s, 0.0], [-s, s, 0.0], [0.0, 0.0, 1.0]])
            .unwrap();
        for n in [g[0][0], g[nx][0], g[0][ny], g[nx][ny]] {
            fix(&mut m, n, &[0, 1, 2]);
        }
        m.add_point_spring(
            g[2][ny],
            [0.0, 0.0, 1e7, 0.0, 0.0, 0.0],
            structural_analysis::SpringDirection::Linear,
        )
        .unwrap();
        let (r, eq) = solve(&m);
        println!(
            "| {f:?} | relative equilibrium error {eq:.2e} | shells {} |",
            r.shell_results.len()
        );
        assert!(eq < 1e-9, "{f:?}: {eq:e}");
        assert_eq!(r.shell_results.len(), shells.len() + 1);
        // total vertical load check: self-weight resultant
        let s2 = FrameSolver3D::from_model(&m).unwrap();
        let fz: f64 = s2.load_vector_global().iter().skip(2).step_by(6).sum();
        let expect =
            -2e3 * 2.0 + 700.0 * (2.0 / 8.0) - 2500.0 * 0.15 * 9.81 * 2.125 - 5e3 - 1e3 * 0.125;
        // (the member load acts along the member's local z, horizontal here)
        assert!(
            (fz - expect).abs() < 1e-9 * expect.abs(),
            "{fz} vs {expect}"
        );
    }
}

#[test]
fn tilted_plate_matches_flat_plate() {
    // An 8×8 SS plate rotated arbitrarily in space, loaded by LocalZ
    // pressure, gives the same normal deflection and moments.
    let flat = square_plate(8, 100.0, Thin, false, false);
    let n = 8;
    let (a, e, nu, t) = (1.0f64, 1e7, 0.3, 0.01f64);
    let d = e * t.powi(3) / (12.0 * (1.0 - nu * nu));
    let rot = |p: [f64; 3]| -> [f64; 3] {
        let (al, be) = (0.5f64, -0.8f64);
        let q = [
            p[0],
            al.cos() * p[1] - al.sin() * p[2],
            al.sin() * p[1] + al.cos() * p[2],
        ];
        [
            be.cos() * q[0] + be.sin() * q[2],
            q[1],
            -be.sin() * q[0] + be.cos() * q[2],
        ]
    };
    let ex = rot([1.0, 0.0, 0.0]);
    let ez = rot([0.0, 0.0, 1.0]);
    let mut m = FrameModel3D::new();
    let mut g = vec![vec![0usize; n + 1]; n + 1];
    for i in 0..=n {
        for j in 0..=n {
            let p = rot([a * i as f64 / n as f64, a * j as f64 / n as f64, 0.0]);
            g[i][j] = m.add_node(p[0], p[1], p[2]).unwrap();
        }
    }
    for i in 0..n {
        for j in 0..n {
            let el = shell_raw(
                &[g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]],
                t,
                e,
                nu,
                0.0,
                Thin,
            )
            .with_local_x(ex)
            .unwrap();
            let s = m.add_shell(el).unwrap();
            m.add_shell_pressure(s, -1.0, ShellLoadDir::LocalZ).unwrap();
        }
    }
    for i in 0..=n {
        for j in 0..=n {
            if i == 0 || j == 0 || i == n || j == n {
                fix(&mut m, g[i][j], &[0, 1, 2]);
            }
        }
    }
    // in-plane drilling of edge nodes: restrain the global rotation about
    // the plate normal through node axes
    for i in 0..=n {
        for j in 0..=n {
            if i == 0 || j == 0 || i == n || j == n {
                m.set_node_axes(g[i][j], [ex, rot([0.0, 1.0, 0.0]), ez])
                    .unwrap();
                fix(&mut m, g[i][j], &[5]);
            }
        }
    }
    let (r, eq) = solve(&m);
    let c = g[n / 2][n / 2];
    let u = &r.displacements[6 * c..6 * c + 3];
    let w = -(u[0] * ez[0] + u[1] * ez[1] + u[2] * ez[2]) / (a.powi(4) / d);
    let mx = -nodal_averaged_shell_results(&r, ShellComponent::Mx)[c];
    println!(
        "\nTilted plate: w {w:.6} (flat {:.6}), Mx {mx:.5} (flat {:.5})",
        flat.w, flat.m_centre
    );
    assert!(eq < 1e-9);
    assert!((w - flat.w).abs() < 1e-9 * flat.w, "{w} vs {}", flat.w);
    assert!((mx - flat.m_centre).abs() < 1e-8 * flat.m_centre);
}

#[test]
fn shell_only_modal_and_postprocessing() {
    // SS square plate, fundamental frequency ω = 2π² /a² · √(D/(ρt)).
    let (a, e, nu, t, rho) = (1.0f64, 2.1e11, 0.3, 0.01f64, 7850.0);
    let n = 16;
    let d = e * t.powi(3) / (12.0 * (1.0 - nu * nu));
    let mut m = FrameModel3D::new();
    let mut g = vec![vec![0usize; n + 1]; n + 1];
    for i in 0..=n {
        for j in 0..=n {
            g[i][j] = m
                .add_node(a * i as f64 / n as f64, a * j as f64 / n as f64, 0.0)
                .unwrap();
        }
    }
    mesh_grid(&mut m, &g, t, e, nu, rho, Thin, false);
    for i in 0..=n {
        for j in 0..=n {
            // out-of-plane only problem: membrane DOFs fixed
            fix(&mut m, g[i][j], &[0, 1, 5]);
            if i == 0 || j == 0 || i == n || j == n {
                fix(&mut m, g[i][j], &[2]);
            }
        }
    }
    let mass = MassInput {
        consistent: false,
        directions: [true; 3],
        ..Default::default()
    };
    let modal = structural_analysis::modal_analysis(&m, &mass, 1, Default::default()).unwrap();
    let w_ref = 2.0 * std::f64::consts::PI.powi(2) / (a * a) * (d / (rho * t)).sqrt();
    let w1 = modal.omega[0];
    println!(
        "\nSS plate f1: ω = {w1:.4} rad/s vs Kirchhoff {w_ref:.4} ({:+.2} %)",
        pct(w1, w_ref)
    );
    assert!(pct(w1, w_ref).abs() < 2.0);

    // post-processing helpers
    m.add_shell_self_weight([0.0, 0.0, -9.81]).unwrap();
    let (r, _) = solve(&m);
    let groups = coplanar_shell_groups(&r, 1.0);
    assert_eq!(groups.len(), 1);
    let all = nodal_averaged_shell_results(&r, ShellComponent::VonMisesMax);
    let sub = nodal_averaged_shell_results_in(&r, ShellComponent::VonMisesMax, &groups[0]);
    assert_eq!(all.len(), m.n_nodes());
    assert!(all.iter().zip(&sub).all(|(x, y)| x == y));
    let c = g[n / 2][n / 2];
    assert!(all[c] > 0.0);
    // results recomputed from displacements equal the stored ones
    let again = m.shell_results(&r.displacements).unwrap();
    assert_eq!(again, r.shell_results);
}
