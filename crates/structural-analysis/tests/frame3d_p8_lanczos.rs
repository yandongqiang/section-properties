//! P8: shift-invert block Lanczos eigen solver — agreement with the
//! subspace iteration and closed-form values, Sturm-verified completeness
//! (missed modes, exactly repeated and clustered eigenvalues), rigid-body
//! modes with a negative shift, buckling, and a performance comparison.

use std::f64::consts::PI;
use std::time::Instant;
use structural_analysis::{
    Dof3D, EigenMethod, EigenOptions, FrameModel3D, FrameSection3D, FrameSolver3D, MassInput,
    ModalResult, SpringDirection, buckling_analysis, modal_analysis, modal_analysis_with,
    sturm_count,
};

const E: f64 = 2.0e11;
const G: f64 = 8.0e10;
const RHO_A: f64 = 78.5;

fn opts(method: EigenMethod) -> EigenOptions {
    EigenOptions {
        method,
        ..Default::default()
    }
}

fn tight_subspace() -> EigenOptions {
    EigenOptions {
        tolerance: 1e-13,
        max_iterations: 5000,
        method: EigenMethod::Subspace,
        shift: None,
    }
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

fn line_mass(m: &FrameModel3D, mbar: f64, consistent: bool) -> MassInput {
    MassInput {
        member_line_mass: vec![mbar; m.n_members()],
        consistent,
        directions: [true; 3],
        nodal: Vec::new(),
    }
}

fn assert_sturm(r: &ModalResult) {
    let st = r.sturm.expect("sturm check");
    assert_eq!(st.found, r.omega.len());
    assert!(st.passed(), "{st:?}");
}

/// Planar (X–Y) beam along X; out-of-plane DOFs restrained.
fn planar_beam(n: usize, len: f64, iz: f64) -> FrameModel3D {
    let s = FrameSection3D::new(E, G, 1.0e-2, 4.0e-5, iz, 3.0e-6).unwrap();
    let mut m = FrameModel3D::new();
    for i in 0..=n {
        let id = m.add_node(len * i as f64 / n as f64, 0.0, 0.0).unwrap();
        for d in [Dof3D::Uz, Dof3D::Rx, Dof3D::Ry] {
            m.fix_dof(id, d, 0.0).unwrap();
        }
    }
    for i in 0..n {
        m.add_member(i, i + 1, s, [0.0, 1.0, 0.0]).unwrap();
    }
    m
}

/// `count` identical, unconnected 3-D cantilever columns along Z with a
/// doubly-symmetric section (Iy = Iz): every bending frequency has
/// multiplicity `2·count`.
fn columns(count: usize, n: usize, h: f64, iz_scale: &[f64]) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    for c in 0..count {
        let i = 2.0e-5 * iz_scale.get(c).copied().unwrap_or(1.0);
        let s = FrameSection3D::new(E, G, 1.0e-2, i, i, 3.0e-5).unwrap();
        let base = m.add_node(10.0 * c as f64, 0.0, 0.0).unwrap();
        m.fix_node(base).unwrap();
        let mut last = base;
        for k in 1..=n {
            let id = m
                .add_node(10.0 * c as f64, 0.0, h * k as f64 / n as f64)
                .unwrap();
            m.add_member(last, id, s, [1.0, 0.0, 0.0]).unwrap();
            last = id;
        }
    }
    m
}

/// The P7 demo girder: 3 spans 30 + 40 + 30 m, 5 m elements, C50 box
/// section, self-weight mass ρ = 7850 kg/m³ (the app default) · A.
fn three_span_girder() -> (FrameModel3D, MassInput) {
    let mut m = FrameModel3D::new();
    let mut sup = vec![m.add_node(0.0, 0.0, 0.0).unwrap()];
    let mut x = 0.0;
    let mut last = sup[0];
    let s = FrameSection3D::new(3.45e10, 1.38e10, 6.5, 45.0, 5.2, 9.0).unwrap();
    for span in [30.0, 40.0, 30.0] {
        for k in 1..=(span / 5.0) as usize {
            let id = m.add_node(x + 5.0 * k as f64, 0.0, 0.0).unwrap();
            m.add_member(last, id, s, [0.0, 1.0, 0.0]).unwrap();
            last = id;
        }
        x += span;
        sup.push(last);
    }
    for (i, &n) in sup.iter().enumerate() {
        if i == 1 {
            m.fix_dof(n, Dof3D::Ux, 0.0).unwrap();
        }
        for d in [Dof3D::Uy, Dof3D::Uz, Dof3D::Rx] {
            m.fix_dof(n, d, 0.0).unwrap();
        }
    }
    let mass = line_mass(&m, 7850.0 * 6.5, true);
    (m, mass)
}

#[test]
fn lanczos_matches_subspace_and_full_spectrum_on_small_models() {
    // Cantilever (consistent and lumped), simply supported beam.
    for consistent in [true, false] {
        for bc in 0..2 {
            let mut m = planar_beam(10, 4.0, 1.0e-5);
            if bc == 0 {
                m.fix_node(0).unwrap();
            } else {
                m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
                m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
                m.fix_dof(10, Dof3D::Uy, 0.0).unwrap();
            }
            let mass = line_mass(&m, RHO_A, consistent);
            let rl = modal_analysis(&m, &mass, 6, opts(EigenMethod::Lanczos)).unwrap();
            assert_eq!(rl.method, EigenMethod::Lanczos);
            assert!(rl.converged);
            assert_sturm(&rl);
            let rs = modal_analysis(&m, &mass, 6, tight_subspace()).unwrap();
            // "Dense" reference: every finite mode (the Lanczos basis spans
            // the whole range of Op, Rayleigh–Ritz is then exact).
            let all = modal_analysis(&m, &mass, 1000, opts(EigenMethod::Lanczos)).unwrap();
            let all_s = modal_analysis(&m, &mass, 1000, tight_subspace()).unwrap();
            assert_eq!(all.omega.len(), all_s.omega.len());
            assert_sturm(&all);
            for i in 0..6 {
                assert!(
                    rel(rl.omega[i], rs.omega[i]) < 1e-10,
                    "{} vs {}",
                    rl.omega[i],
                    rs.omega[i]
                );
                assert!(rel(rl.omega[i], all.omega[i]) < 1e-10);
                // Mass-normalised shapes agree up to sign.
                let diff = |sg: f64| -> f64 {
                    rl.shapes[i]
                        .iter()
                        .zip(&rs.shapes[i])
                        .map(|(a, b)| (a - sg * b).abs())
                        .fold(0.0, f64::max)
                };
                let d = diff(1.0).min(diff(-1.0));
                let big = rs.shapes[i].iter().fold(0.0f64, |a, v| a.max(v.abs()));
                assert!(d < 1e-6 * big, "mode {i} shape diff {d:e}");
            }
            for i in 0..all.omega.len() {
                assert!(rel(all.omega[i], all_s.omega[i]) < 1e-8, "mode {i}");
            }
            eprintln!(
                "small bc{bc} consistent={consistent}: ω1..3 {:?}, all {} modes, Lanczos steps {} restarts {}",
                &rl.omega[..3],
                all.omega.len(),
                rl.iterations,
                rl.restarts
            );
        }
    }
}

#[test]
fn three_span_girder_all_lowest_modes() {
    let (m, mass) = three_span_girder();
    let expected = [2.4386, 3.9919, 4.7890, 7.0627, 7.1737, 7.4911];
    let r = modal_analysis(&m, &mass, 6, EigenOptions::default()).unwrap();
    let st = r.sturm.unwrap();
    eprintln!(
        "3-span Lanczos f = {:?}\n  sturm {st:?}, steps {}",
        r.frequency, r.iterations
    );
    assert_eq!(r.method, EigenMethod::Lanczos);
    assert_eq!(st.found, 6);
    assert_eq!(st.count, 6);
    assert!(st.passed());
    for (i, e) in expected.iter().enumerate() {
        assert!(
            rel(r.frequency[i], *e) < 5e-5,
            "mode {i}: {} vs {e}",
            r.frequency[i]
        );
    }
    let reference = modal_analysis(&m, &mass, 14, tight_subspace()).unwrap();
    for i in 0..6 {
        assert!(rel(r.frequency[i], reference.frequency[i]) < 1e-9);
    }
    // Sturm counts at the midpoints between consecutive modes.
    let solver = FrameSolver3D::from_model(&m).unwrap();
    for i in 0..5 {
        let w = 0.5 * (r.omega[i].powi(2) + r.omega[i + 1].powi(2));
        assert_eq!(sturm_count(&solver, &mass, w).unwrap(), i + 1);
    }
    // The default subspace iteration on the same model (P7 behaviour).
    let rs = modal_analysis(&m, &mass, 6, opts(EigenMethod::Subspace)).unwrap();
    eprintln!("  subspace sturm {:?}", rs.sturm.unwrap());
    assert!(rs.sturm.unwrap().passed());
}

#[test]
fn repeated_eigenvalues_of_symmetric_columns() {
    // One column: pairs (multiplicity 2 ≤ block size).
    let h = 6.0;
    let m1 = columns(1, 12, h, &[]);
    for consistent in [true, false] {
        let mass = line_mass(&m1, RHO_A, consistent);
        let r = modal_analysis(&m1, &mass, 6, EigenOptions::default()).unwrap();
        assert_sturm(&r);
        let mut worst = 0.0f64;
        for k in 0..2 {
            worst = worst.max(rel(r.omega[2 * k], r.omega[2 * k + 1]));
        }
        eprintln!(
            "1 column consistent={consistent}: ω {:?} pair rel diff {worst:.2e}",
            r.omega
        );
        assert!(worst < 1e-10);
        let ex = 1.875_104_07f64.powi(2) * (E * 2.0e-5 / (RHO_A * h.powi(4))).sqrt();
        if consistent {
            assert!(rel(r.omega[0], ex) < 1e-4);
        }
    }
    // Four identical columns: multiplicity 8 > block size 3.
    let m4 = columns(4, 8, h, &[]);
    let mass = line_mass(&m4, RHO_A, true);
    let r = modal_analysis(&m4, &mass, 16, EigenOptions::default()).unwrap();
    let st = r.sturm.unwrap();
    eprintln!(
        "4 columns: ω {:?}\n  sturm {st:?}, steps {} restarts {}",
        r.omega, r.iterations, r.restarts
    );
    assert_sturm(&r);
    assert_eq!(r.omega.len(), 16);
    let mut worst = 0.0f64;
    for g in 0..2 {
        for k in 1..8 {
            worst = worst.max(rel(r.omega[8 * g + k], r.omega[8 * g]));
        }
    }
    eprintln!("  multiplicity-8 groups rel spread {worst:.2e}");
    assert!(worst < 1e-9);
    let reference = modal_analysis(&m4, &mass, 16, tight_subspace()).unwrap();
    for i in 0..16 {
        assert!(rel(r.omega[i], reference.omega[i]) < 1e-9, "mode {i}");
    }
}

#[test]
fn clustered_eigenvalues() {
    // Three columns with I differing by 1e-6 / 2e-6: clusters of 6 modes
    // with relative gaps ~5e-7.
    let m = columns(3, 8, 6.0, &[1.0, 1.0 + 1e-6, 1.0 + 2e-6]);
    let mass = line_mass(&m, RHO_A, true);
    let r = modal_analysis(&m, &mass, 12, EigenOptions::default()).unwrap();
    assert_sturm(&r);
    let reference = modal_analysis(&m, &mass, 1000, opts(EigenMethod::Lanczos)).unwrap();
    let reference_s = modal_analysis(&m, &mass, 12, tight_subspace()).unwrap();
    for i in 0..12 {
        assert!(rel(r.omega[i], reference.omega[i]) < 1e-10, "mode {i}");
        assert!(rel(r.omega[i], reference_s.omega[i]) < 1e-9, "mode {i}");
    }
    let gap = rel(r.omega[2], r.omega[0]);
    eprintln!(
        "clustered: ω[0..6] {:?} (cluster spread {gap:.2e})",
        &r.omega[..6]
    );
    assert!(gap > 1e-7 && gap < 1e-5);
}

#[test]
fn rigid_body_modes_with_negative_shift() {
    // Free-free planar beam: K is singular (3 in-plane rigid-body modes).
    let n = 16;
    let len = 4.0;
    let iz = 1.0e-5;
    let m = planar_beam(n, len, iz);
    let mass = line_mass(&m, RHO_A, true);
    let ex1 = 4.730_040_745f64.powi(2) * (E * iz / (RHO_A * len.powi(4))).sqrt();
    for shift in [None, Some(-10.0)] {
        let o = EigenOptions {
            shift,
            ..Default::default()
        };
        let r = modal_analysis(&m, &mass, 5, o).unwrap();
        eprintln!("free-free shift {shift:?}: ω {:?}", r.omega);
        assert_eq!(r.method, EigenMethod::Lanczos);
        assert_sturm(&r);
        for (k, w) in r.omega.iter().take(3).enumerate() {
            assert!(*w < 1e-3 * ex1, "rigid mode {k}: {w}");
        }
        assert!(rel(r.omega[3], ex1) < 1e-4, "{} vs {ex1}", r.omega[3]);
    }
    // A very soft spring support instead of a mechanism.
    let mut m2 = planar_beam(n, len, iz);
    m2.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
    m2.add_point_spring(0, [0.0, 1.0, 0.0, 0.0, 0.0, 0.0], SpringDirection::Linear)
        .unwrap();
    m2.add_point_spring(n, [0.0, 1.0, 0.0, 0.0, 0.0, 0.0], SpringDirection::Linear)
        .unwrap();
    let r = modal_analysis(
        &m2,
        &line_mass(&m2, RHO_A, true),
        4,
        EigenOptions::default(),
    )
    .unwrap();
    let rs = modal_analysis(&m2, &line_mass(&m2, RHO_A, true), 4, tight_subspace()).unwrap();
    eprintln!(
        "soft springs: Lanczos {:?} subspace {:?}",
        r.omega, rs.omega
    );
    assert_sturm(&r);
    for i in 0..4 {
        assert!(rel(r.omega[i], rs.omega[i]) < 1e-8);
    }
    // An explicit shift above the first eigenvalue is rejected → fallback.
    let o = EigenOptions {
        shift: Some(1.0e6),
        ..Default::default()
    };
    let r = modal_analysis(&m2, &line_mass(&m2, RHO_A, true), 4, o).unwrap();
    assert_eq!(r.method, EigenMethod::Subspace);
}

#[test]
fn buckling_lanczos_matches_subspace() {
    let n = 16;
    let len = 4.0;
    let iz = 1.0e-5;
    let pe = PI * PI * E * iz / (len * len);
    let unit = vec![-1.0; n];
    let mut m = planar_beam(n, len, iz);
    m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
    m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
    let rl = buckling_analysis(&m, &unit, None, 4, true, opts(EigenMethod::Lanczos)).unwrap();
    let rs = buckling_analysis(&m, &unit, None, 4, true, opts(EigenMethod::Subspace)).unwrap();
    let st = rl.sturm.expect("sturm");
    eprintln!(
        "buckling λ Lanczos {:?} subspace {:?} sturm {st:?}",
        rl.factors, rs.factors
    );
    assert_eq!(rl.method, EigenMethod::Lanczos);
    assert!(st.passed() && st.found == 4);
    assert!(rs.sturm.is_none());
    for k in 0..4 {
        assert!(rel(rl.factors[k], rs.factors[k]) < 1e-8);
        let ex = ((k + 1) as f64).powi(2) * pe;
        assert!(rel(rl.factors[k], ex) < 2e-3 * (k + 1) as f64);
    }
    // Both signs: compression in half the members, tension in the others.
    let mixed: Vec<f64> = (0..n).map(|i| if i < n / 2 { -1.0 } else { 1.0 }).collect();
    let bl = buckling_analysis(&m, &mixed, None, 6, false, opts(EigenMethod::Lanczos)).unwrap();
    let bs = buckling_analysis(&m, &mixed, None, 6, false, opts(EigenMethod::Subspace)).unwrap();
    let st = bl.sturm.unwrap();
    eprintln!(
        "both signs: Lanczos {:?}\n  subspace {:?} sturm {st:?}",
        bl.factors, bs.factors
    );
    assert!(st.passed());
    assert!(bl.factors.iter().any(|v| *v > 0.0) && bl.factors.iter().any(|v| *v < 0.0));
    // ±λ pairs of equal |λ| may come in either order: compare sorted.
    let sorted = |v: &[f64]| {
        let mut v = v.to_vec();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        v
    };
    let (sl, ss) = (sorted(&bl.factors), sorted(&bs.factors));
    for k in 0..6 {
        assert!(rel(sl[k], ss[k]) < 1e-7, "{k}");
    }
    // Doubly symmetric column (3-D): pairs of equal buckling loads.
    let c = columns(1, 12, 6.0, &[]);
    let ax = vec![-1.0; c.n_members()];
    let r = buckling_analysis(&c, &ax, None, 4, true, EigenOptions::default()).unwrap();
    assert!(r.sturm.unwrap().passed());
    assert!(rel(r.factors[0], r.factors[1]) < 1e-10);
    let ex = PI * PI * E * 2.0e-5 / (4.0 * 36.0);
    assert!(rel(r.factors[0], ex) < 1e-4);
}

/// Wall time Lanczos vs subspace on the P6 5082-DOF space frame (printed).
#[test]
fn performance_space_frame_lanczos_vs_subspace() {
    let (nx, ny, nz, h) = (10usize, 10usize, 6usize, 3.0);
    let s = FrameSection3D::new(E, G, 1.0e-2, 4.0e-5, 1.0e-5, 3.0e-6).unwrap();
    let mut m = FrameModel3D::new();
    let id = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                m.add_node(i as f64 * 6.0, k as f64 * h, j as f64 * 6.0)
                    .unwrap();
            }
        }
    }
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                if k == 0 {
                    m.fix_node(id(i, j, k)).unwrap();
                    continue;
                }
                m.add_member(id(i, j, k - 1), id(i, j, k), s, [1.0, 0.0, 0.0])
                    .unwrap();
                if i > 0 {
                    m.add_member(id(i - 1, j, k), id(i, j, k), s, [0.0, 1.0, 0.0])
                        .unwrap();
                }
                if j > 0 {
                    m.add_member(id(i, j - 1, k), id(i, j, k), s, [0.0, 1.0, 0.0])
                        .unwrap();
                }
            }
        }
    }
    let mass = line_mass(&m, RHO_A, true);
    let solver = FrameSolver3D::from_model(&m).unwrap();
    let mut rows = Vec::new();
    for n_modes in [12usize, 50] {
        let mut res: Vec<ModalResult> = Vec::new();
        for method in [EigenMethod::Lanczos, EigenMethod::Subspace] {
            let t = Instant::now();
            let r = modal_analysis_with(&solver, &mass, n_modes, opts(method)).unwrap();
            let dt = t.elapsed();
            assert_eq!(r.method, method);
            assert_sturm(&r);
            rows.push(format!(
                "{} DOF, {n_modes} modes, {method:?}: {dt:.2?}, {} iterations, {} restarts",
                m.n_dof(),
                r.iterations,
                r.restarts
            ));
            res.push(r);
        }
        for i in 0..n_modes {
            assert!(rel(res[0].omega[i], res[1].omega[i]) < 1e-8, "mode {i}");
        }
    }
    for r in rows {
        eprintln!("perf: {r}");
    }
}
