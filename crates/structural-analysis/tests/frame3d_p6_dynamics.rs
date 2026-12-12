//! Civil NX P6: modal, buckling, P-Δ and response spectrum analysis
//! against closed-form / hand-calculated benchmarks.

use std::f64::consts::PI;
use structural_analysis::{
    Dof3D, EigenOptions, FrameModel3D, FrameSection3D, FrameSolver3D, MassInput, ModalCombination,
    buckling_analysis, combine_modal_values, cqc_coefficient, member_axial_forces, modal_analysis,
    p_delta_iterate, response_spectrum,
};

const E: f64 = 2.0e11;
const G: f64 = 8.0e10;
const A: f64 = 1.0e-2;
const IZ: f64 = 1.0e-5;
const IY: f64 = 4.0e-5;
const L: f64 = 4.0;
const RHO_A: f64 = 78.5; // kg/m

fn sec() -> FrameSection3D {
    FrameSection3D::new(E, G, A, IY, IZ, 3.0e-6).unwrap()
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

/// Planar (X–Y) beam along X of `n` elements; out-of-plane DOFs restrained
/// at every node so only bending about Z (Iz) and axial remain.
fn planar_beam(n: usize, len: f64) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    for i in 0..=n {
        let x = len * i as f64 / n as f64;
        let id = m.add_node(x, 0.0, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Uz, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Rx, 0.0).unwrap();
        m.fix_dof(id, Dof3D::Ry, 0.0).unwrap();
    }
    for i in 0..n {
        m.add_member(i, i + 1, sec(), [0.0, 1.0, 0.0]).unwrap();
    }
    m
}

fn line_mass(model: &FrameModel3D, consistent: bool) -> MassInput {
    MassInput {
        member_line_mass: vec![RHO_A; model.n_members()],
        consistent,
        directions: [true; 3],
        nodal: Vec::new(),
    }
}

fn ebw(beta_l: f64) -> f64 {
    beta_l * beta_l * (E * IZ / (RHO_A * L.powi(4))).sqrt()
}

/// Bending frequencies of the modal result (skip axial modes: those with
/// negligible Y participation are axial for these planar beams).
fn bending_omegas(r: &structural_analysis::ModalResult) -> Vec<f64> {
    (0..r.omega.len())
        .filter(|&i| {
            // bending = Y translations dominate the shape
            let s = &r.shapes[i];
            let uy: f64 = s.iter().skip(1).step_by(6).map(|v| v * v).sum();
            let ux: f64 = s.iter().step_by(6).map(|v| v * v).sum();
            uy > ux
        })
        .map(|i| r.omega[i])
        .collect()
}

#[test]
fn cantilever_frequencies_converge_from_above_with_consistent_mass() {
    let exact = [ebw(1.875_104_07), ebw(4.694_091_13), ebw(7.854_757_44)];
    let mut prev = f64::INFINITY;
    for n in [1usize, 2, 4, 8, 16, 32] {
        let mut m = planar_beam(n, L);
        m.fix_node(0).unwrap();
        let r = modal_analysis(&m, &line_mass(&m, true), 8, EigenOptions::default()).unwrap();
        assert!(r.converged, "n={n} it {}", r.iterations);
        let w = bending_omegas(&r);
        let e1 = rel(w[0], exact[0]);
        eprintln!(
            "cantilever consistent n={n}: ω1={:.6} exact {:.6} err {:.2e}",
            w[0], exact[0], e1
        );
        assert!(
            w[0] >= exact[0] * (1.0 - 1e-9),
            "consistent mass is an upper bound"
        );
        assert!(w[0] <= prev * (1.0 + 1e-12), "monotone convergence");
        prev = w[0];
        if n >= 8 {
            assert!(e1 < 1e-5, "ω1 error {e1}");
            assert!(rel(w[1], exact[1]) < 1e-3);
            assert!(rel(w[2], exact[2]) < 5e-3);
        }
        if n == 32 {
            assert!(rel(w[2], exact[2]) < 1e-5);
        }
    }
}

#[test]
fn simply_supported_beam_consistent_above_lumped_below() {
    let exact = |k: f64| (k * PI).powi(2) * (E * IZ / (RHO_A * L.powi(4))).sqrt();
    for n in [4usize, 8, 16] {
        let mut m = planar_beam(n, L);
        m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
        m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
        m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        let rc = modal_analysis(&m, &line_mass(&m, true), 6, EigenOptions::default()).unwrap();
        let rl = modal_analysis(&m, &line_mass(&m, false), 6, EigenOptions::default()).unwrap();
        let wc = bending_omegas(&rc);
        let wl = bending_omegas(&rl);
        for k in 0..3 {
            let ex = exact((k + 1) as f64);
            eprintln!(
                "SS n={n} mode {}: consistent {:.4} lumped {:.4} exact {:.4}",
                k + 1,
                wc[k],
                wl[k],
                ex
            );
            assert!(wc[k] > ex * (1.0 - 1e-9));
            assert!(wl[k] < ex * (1.0 + 1e-9));
        }
        if n == 16 {
            assert!(rel(wc[0], exact(1.0)) < 5e-6);
            assert!(rel(wl[0], exact(1.0)) < 2e-3);
        }
    }
}

#[test]
fn effective_mass_sums_to_total_with_all_modes() {
    let n = 20;
    let mut m = planar_beam(n, L);
    m.fix_node(0).unwrap();
    let mass = line_mass(&m, false);
    // Free mass DOFs: Ux, Uy of 20 nodes → 40 finite modes.
    let r = modal_analysis(&m, &mass, 40, EigenOptions::default()).unwrap();
    assert_eq!(r.omega.len(), 40);
    let tot_y = RHO_A * L * (1.0 - 0.5 / n as f64); // support half-element mass excluded
    assert!(
        rel(r.total_mass[1], tot_y) < 1e-12,
        "mobilised mass {}",
        r.total_mass[1]
    );
    let sum_x = r.cumulative_ratio(39, 0);
    let sum_y = r.cumulative_ratio(39, 1);
    eprintln!("Σ ratio X {sum_x:.12} Y {sum_y:.12}");
    assert!((sum_x - 1.0).abs() < 1e-8 && (sum_y - 1.0).abs() < 1e-8);
    // First 5 bending modes already carry > 90 % in Y.
    let r5 = modal_analysis(&m, &mass, 10, EigenOptions::default()).unwrap();
    assert!(r5.cumulative_ratio(9, 1) > 0.9);
    // Consistent mass: still → 100 % with all modes.
    let rc = modal_analysis(&m, &line_mass(&m, true), 60, EigenOptions::default()).unwrap();
    assert!((rc.cumulative_ratio(rc.omega.len() - 1, 1) - 1.0).abs() < 1e-8);
}

#[test]
fn modal_is_invariant_to_orientation_and_node_axes() {
    // Same cantilever in full 3-D along a skew direction with a rotated
    // node frame at the tip: the two bending pairs (Iz, Iy) appear.
    let d = [1.0, 2.0, 2.0];
    let nd = 3.0;
    let n = 8;
    let mut m = FrameModel3D::new();
    for i in 0..=n {
        let t = L * i as f64 / n as f64 / nd;
        m.add_node(d[0] * t, d[1] * t, d[2] * t).unwrap();
    }
    for i in 0..n {
        m.add_member(i, i + 1, sec(), [0.0, 0.0, 1.0]).unwrap();
    }
    m.fix_node(0).unwrap();
    let c = 0.6;
    let s = 0.8;
    m.set_node_axes(n, [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        .unwrap();
    let r = modal_analysis(&m, &line_mass(&m, true), 4, EigenOptions::default()).unwrap();
    let wz = ebw(1.875_104_07);
    let wy = wz * (IY / IZ).sqrt();
    assert!(rel(r.omega[0], wz) < 1e-4, "{} vs {wz}", r.omega[0]);
    assert!(rel(r.omega[1], wy) < 1e-4, "{} vs {wy}", r.omega[1]);
}

/// Euler buckling loads for standard boundary conditions (planar, Iz).
#[test]
fn euler_buckling_loads() {
    let pe = PI * PI * E * IZ / (L * L);
    let n = 16;
    let unit = vec![-1.0; n]; // 1 N compression in every member
    type Bc = fn(&mut FrameModel3D, usize);
    let cases: [(&str, f64, Bc); 4] = [
        ("pinned-pinned", 1.0, |m, n| {
            m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
            m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
            m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        }),
        ("cantilever", 0.25, |m, _| {
            m.fix_node(0).unwrap();
        }),
        ("fixed-fixed", 4.0, |m, n| {
            m.fix_node(0).unwrap();
            m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
            m.fix_dof(n, Dof3D::Rz, 0.0).unwrap();
        }),
        // (4.493409 / π)² = 2.045750
        ("fixed-pinned", 2.045_752, |m, n| {
            m.fix_node(0).unwrap();
            m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        }),
    ];
    for (name, coef, bc) in cases {
        let mut m = planar_beam(n, L);
        bc(&mut m, n);
        let r = buckling_analysis(&m, &unit, None, 3, true, EigenOptions::default()).unwrap();
        let ex = coef * pe;
        eprintln!(
            "{name}: λ1 = {:.3} exact {:.3} err {:.2e}",
            r.factors[0],
            ex,
            rel(r.factors[0], ex)
        );
        assert!(rel(r.factors[0], ex) < 1e-4, "{name}");
        assert!(r.factors[0] > 0.0 && r.factors[1] > r.factors[0]);
    }
    // Pinned-pinned 2nd mode = 4 Pe.
    let mut m = planar_beam(n, L);
    m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
    m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
    let r = buckling_analysis(&m, &unit, None, 3, true, EigenOptions::default()).unwrap();
    assert!(rel(r.factors[1], 4.0 * pe) < 1e-4);
}

/// Buckling from a real reference load case (axial forces from a solve)
/// and with a tension-only reference (no buckling mode → error).
#[test]
fn buckling_from_reference_load_case() {
    let n = 12;
    let p = 1000.0;
    let mut m = planar_beam(n, L);
    m.fix_node(0).unwrap();
    m.add_nodal_load(n, -p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    let st = m.solve().unwrap();
    let ax = member_axial_forces(&st);
    assert!(ax.iter().all(|v| rel(*v, -p) < 1e-9));
    let r = buckling_analysis(&m, &ax, None, 2, true, EigenOptions::default()).unwrap();
    let ex = PI * PI * E * IZ / (4.0 * L * L) / p;
    assert!(rel(r.factors[0], ex) < 1e-4);
    let tension: Vec<f64> = ax.iter().map(|v| -v).collect();
    assert!(buckling_analysis(&m, &tension, None, 2, true, EigenOptions::default()).is_err());
    // Both signs: the reversed load buckles at −λ.
    let both = buckling_analysis(&m, &tension, None, 2, false, EigenOptions::default()).unwrap();
    assert!(rel(both.factors[0], -ex) < 1e-4);
}

/// P-Δ cantilever: exact δ = H/(k³EI)(tan kL − kL); compare also with the
/// 1/(1 − P/Pcr) amplification.
#[test]
fn p_delta_cantilever_tip_deflection() {
    let n = 16;
    let pcr = PI * PI * E * IZ / (4.0 * L * L);
    let h = 100.0;
    for ratio in [0.1, 0.3, 0.5, 0.8] {
        let p = ratio * pcr;
        let mut m = planar_beam(n, L);
        m.fix_node(0).unwrap();
        m.add_nodal_load(n, -p, h, 0.0, 0.0, 0.0, 0.0).unwrap();
        let out = p_delta_iterate(&[(&m, 1.0)], 20, 1e-10).unwrap();
        assert!(out.converged, "history {:?}", out.history);
        let r = FrameSolver3D::from_model_with_axial(&m, Some(&out.axial))
            .unwrap()
            .solve()
            .unwrap();
        let v = r.displacement(n, Dof3D::Uy).unwrap();
        let k = (p / (E * IZ)).sqrt();
        let exact = h / (k.powi(3) * E * IZ) * ((k * L).tan() - k * L);
        let d0 = h * L.powi(3) / (3.0 * E * IZ);
        let amp = 1.0 / (1.0 - ratio);
        eprintln!(
            "P/Pcr={ratio}: δ={v:.6e} exact {exact:.6e} err {:.2e}; δ/δ0 = {:.4} vs 1/(1-P/Pcr) = {amp:.4}; it {}",
            rel(v, exact),
            v / d0,
            out.iterations
        );
        assert!(rel(v, exact) < 1e-4);
        assert!(rel(v / d0, amp) < 0.06);
        // Equilibrium in the deformed state: base moment = H·L + P·δ.
        let mz = r.reaction(0, Dof3D::Rz).unwrap();
        assert!(
            rel(mz.abs(), h * L + p * v) < 1e-3,
            "{mz} vs {}",
            h * L + p * v
        );
    }
}

/// SDOF: massless cantilever column with a tip mass, constant spectrum:
/// base shear = m·Sa exactly, tip displacement Sa/ω².
#[test]
fn response_spectrum_sdof_base_shear() {
    let mut m = planar_beam(4, L);
    m.fix_node(0).unwrap();
    let mass = 2000.0;
    let mi = MassInput {
        member_line_mass: Vec::new(),
        consistent: true,
        directions: [true; 3],
        nodal: vec![(4, [0.0, mass, 0.0, 0.0, 0.0, 0.0])],
    };
    let modal = modal_analysis(&m, &mi, 3, EigenOptions::default()).unwrap();
    assert_eq!(modal.omega.len(), 1);
    let k = 3.0 * E * IZ / L.powi(3);
    assert!(rel(modal.omega[0], (k / mass).sqrt()) < 1e-9);
    assert!(rel(modal.mass_ratio(0, 1), 1.0) < 1e-12);
    let sa = 3.0;
    let solver = FrameSolver3D::from_model(&m).unwrap();
    let (res, _) = response_spectrum(
        &solver,
        &modal,
        &[sa],
        [0.0, 1.0, 0.0],
        0.05,
        ModalCombination::Cqc,
    )
    .unwrap();
    let vb = res.reaction(0, Dof3D::Uy).unwrap();
    assert!(rel(vb, mass * sa) < 1e-9, "{vb}");
    let u = res.displacement(4, Dof3D::Uy).unwrap();
    assert!(rel(u, sa / modal.omega[0].powi(2)) < 1e-9);
    assert!(rel(res.reaction(0, Dof3D::Rz).unwrap(), mass * sa * L) < 1e-9);
}

/// 2-DOF cantilever (masses at L/2 and L) vs a hand 2×2 calculation with
/// SRSS and CQC.
#[test]
fn response_spectrum_two_dof_srss_cqc_hand_check() {
    let (m1, m2) = (3000.0, 1500.0);
    let a = L / 2.0;
    let ei = E * IZ;
    // Flexibility of a cantilever (exact for nodal loads).
    let f11 = a.powi(3) / (3.0 * ei);
    let f12 = a * a * (3.0 * L - a) / (6.0 * ei);
    let f22 = L.powi(3) / (3.0 * ei);
    let det = f11 * f22 - f12 * f12;
    let k = [[f22 / det, -f12 / det], [-f12 / det, f11 / det]];
    // det(K − ω²M) = 0
    let aa = m1 * m2;
    let bb = -(k[0][0] * m2 + k[1][1] * m1);
    let cc = k[0][0] * k[1][1] - k[0][1] * k[1][0];
    let disc = (bb * bb - 4.0 * aa * cc).sqrt();
    let w2 = [(-bb - disc) / (2.0 * aa), (-bb + disc) / (2.0 * aa)];
    let sa_fn = |w: f64| 2.5 * 0.16 * 9.81 * (0.4 / (2.0 * PI / w)).min(1.0);
    let zeta = 0.05;
    let mut base = [0.0; 2];
    let mut tip = [0.0; 2];
    let mut om = [0.0; 2];
    for i in 0..2 {
        // φ = [1, r], (k11 − ω²m1) + k12 r = 0
        let r = -(k[0][0] - w2[i] * m1) / k[0][1];
        let mn = m1 + m2 * r * r;
        let n = 1.0 / mn.sqrt();
        let phi = [n, r * n];
        let gam = m1 * phi[0] + m2 * phi[1];
        let w = w2[i].sqrt();
        om[i] = w;
        let s = gam * sa_fn(w) / w2[i];
        let u = [s * phi[0], s * phi[1]];
        // equivalent static forces F = K u, base shear = ΣF
        let f0 = k[0][0] * u[0] + k[0][1] * u[1];
        let f1 = k[1][0] * u[0] + k[1][1] * u[1];
        base[i] = f0 + f1;
        tip[i] = u[1];
    }
    let srss_v = (base[0].powi(2) + base[1].powi(2)).sqrt();
    let rho = cqc_coefficient(om[0], om[1], zeta, zeta);
    let cqc_v = (base[0].powi(2) + base[1].powi(2) + 2.0 * rho * base[0] * base[1]).sqrt();
    let cqc_tip = (tip[0].powi(2) + tip[1].powi(2) + 2.0 * rho * tip[0] * tip[1]).sqrt();
    eprintln!("hand: ω {om:?} V modal {base:?} SRSS {srss_v:.3} CQC {cqc_v:.3} ρ12 {rho:.3e}");

    let mut mdl = planar_beam(2, L);
    mdl.fix_node(0).unwrap();
    let mi = MassInput {
        member_line_mass: Vec::new(),
        consistent: true,
        directions: [true; 3],
        nodal: vec![
            (1, [0.0, m1, 0.0, 0.0, 0.0, 0.0]),
            (2, [0.0, m2, 0.0, 0.0, 0.0, 0.0]),
        ],
    };
    let modal = modal_analysis(&mdl, &mi, 4, EigenOptions::default()).unwrap();
    assert_eq!(modal.omega.len(), 2);
    for i in 0..2 {
        assert!(rel(modal.omega[i], om[i]) < 1e-9);
    }
    let sa: Vec<f64> = modal.omega.iter().map(|w| sa_fn(*w)).collect();
    let solver = FrameSolver3D::from_model(&mdl).unwrap();
    for (rule, expect_v) in [
        (ModalCombination::Srss, srss_v),
        (ModalCombination::Cqc, cqc_v),
    ] {
        let (res, per) =
            response_spectrum(&solver, &modal, &sa, [0.0, 1.0, 0.0], zeta, rule).unwrap();
        let v = res.reaction(0, Dof3D::Uy).unwrap();
        assert!(rel(v, expect_v) < 1e-8, "{rule:?}: {v} vs {expect_v}");
        for i in 0..2 {
            let vi = per[i].reaction(0, Dof3D::Uy).unwrap();
            assert!(rel(vi.abs(), base[i].abs()) < 1e-8);
        }
        if rule == ModalCombination::Cqc {
            let t = res.displacement(2, Dof3D::Uy).unwrap();
            assert!(rel(t, cqc_tip) < 1e-8);
        }
    }
    // Generic combiner equals hand formula.
    let c = combine_modal_values(&base, &om, zeta, ModalCombination::Cqc);
    assert!(rel(c, cqc_v) < 1e-12);
}

/// Rigid link (master–slave) carries a slave's nodal mass to the master.
#[test]
fn modal_with_rigid_link_mass() {
    use structural_analysis::Link3D;
    let mut m = planar_beam(4, L);
    m.fix_node(0).unwrap();
    let s = m.add_node(L, 0.0, 0.0).unwrap(); // coincident slave
    m.add_link(Link3D::Rigid {
        master: 4,
        slave: s,
        dofs: [true; 6],
    })
    .unwrap();
    let mass = 1000.0;
    let mi = MassInput {
        member_line_mass: Vec::new(),
        consistent: true,
        directions: [true; 3],
        nodal: vec![(s, [0.0, mass, 0.0, 0.0, 0.0, 0.0])],
    };
    let r = modal_analysis(&m, &mi, 2, EigenOptions::default()).unwrap();
    let k = 3.0 * E * IZ / L.powi(3);
    assert!(rel(r.omega[0], (k / mass).sqrt()) < 1e-9);
}

/// Rough performance figure for a larger 3-D frame (printed, not timed).
#[test]
fn modal_performance_space_frame() {
    let nx = 10;
    let ny = 10;
    let nz = 6; // stories
    let h = 3.0;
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
                m.add_member(id(i, j, k - 1), id(i, j, k), sec(), [1.0, 0.0, 0.0])
                    .unwrap();
                if i > 0 {
                    m.add_member(id(i - 1, j, k), id(i, j, k), sec(), [0.0, 1.0, 0.0])
                        .unwrap();
                }
                if j > 0 {
                    m.add_member(id(i, j - 1, k), id(i, j, k), sec(), [0.0, 1.0, 0.0])
                        .unwrap();
                }
            }
        }
    }
    let t = std::time::Instant::now();
    let r = modal_analysis(
        &m,
        &line_mass(&m, true),
        12,
        EigenOptions {
            tolerance: 1e-8,
            max_iterations: 100,
            ..Default::default()
        },
    )
    .unwrap();
    eprintln!(
        "space frame {} nodes / {} members / {} DOF: 12 modes in {:.2?}, {} iterations, T1 = {:.4} s",
        m.n_nodes(),
        m.n_members(),
        m.n_dof(),
        t.elapsed(),
        r.iterations,
        r.period[0]
    );
    assert!(r.converged);
    // P7: Sturm sequence check on the 5k-DOF space frame.
    let st = r.sturm.expect("sturm check");
    eprintln!(
        "sturm: shift {:.4e}, count {}, found {}",
        st.shift, st.count, st.found
    );
    assert!(st.passed());
}
