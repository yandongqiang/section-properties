//! Civil NX P4: non-prismatic (tapered) 3-D beam element, rigid end
//! offsets, node local axes, springs and links.

use structural_analysis::{
    Dof3D, FrameElement3D, FrameMemberLoad, FrameModel3D, FrameSection3D, Link3D, SpringDirection,
    Taper3D, TaperVariation,
};

const E: f64 = 2.0e11;
const G: f64 = 8.0e10;

fn sec(a: f64, iy: f64, iz: f64, j: f64) -> FrameSection3D {
    FrameSection3D::new(E, G, a, iy, iz, j).unwrap()
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

fn loads(m: usize) -> Vec<FrameMemberLoad> {
    vec![
        FrameMemberLoad::UniformAxial {
            member_idx: m,
            q_x: 3.0e3,
        },
        FrameMemberLoad::UniformY {
            member_idx: m,
            q_y: -5.0e3,
        },
        FrameMemberLoad::UniformZ {
            member_idx: m,
            q_z: 2.0e3,
        },
        FrameMemberLoad::LinearY {
            member_idx: m,
            q_i: 1.0e3,
            q_j: 7.0e3,
        },
        FrameMemberLoad::LinearZ {
            member_idx: m,
            q_i: -4.0e3,
            q_j: 2.0e3,
        },
        FrameMemberLoad::PointLoad {
            member_idx: m,
            xi: 0.3,
            f_x: 1.0e3,
            f_y: -2.0e3,
            f_z: 3.0e3,
        },
    ]
}

#[test]
fn prismatic_limit_equals_existing_element() {
    let s = sec(1.2e-2, 3.0e-4, 1.1e-4, 2.0e-6);
    let pi = (0.0, 0.0, 0.0);
    let pj = (3.0, 1.0, 0.5);
    let plain = FrameElement3D::new(0, 1, s, [0.0, 1.0, 0.0]).unwrap();
    for var in [
        TaperVariation::Linear,
        TaperVariation::Parabolic,
        TaperVariation::Cubic,
    ] {
        let mut t = plain.clone();
        t.set_taper(Some(Taper3D {
            section_j: s,
            var_y: var,
            var_z: var,
        }));
        let k0 = plain.local_stiffness(pi, pj).unwrap();
        let k1 = t.local_stiffness(pi, pj).unwrap();
        let scale = k0.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        for a in 0..12 {
            for c in 0..12 {
                assert!(
                    (k0[a][c] - k1[a][c]).abs() < 1e-9 * scale,
                    "K[{a}][{c}] {} vs {}",
                    k0[a][c],
                    k1[a][c]
                );
            }
        }
        let l = plain.length(pi, pj);
        for ld in loads(0) {
            let f0 = plain.equivalent_loads_local(&ld, l);
            let f1 = t.equivalent_loads_local(&ld, l);
            let sc = f0.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            for k in 0..12 {
                assert!(
                    (f0[k] - f1[k]).abs() < 1e-9 * sc,
                    "{ld:?} f[{k}] {} vs {}",
                    f0[k],
                    f1[k]
                );
            }
        }
    }
}

/// Cantilever with Iz varying linearly from I0 (clamp) to r·I0 (tip):
/// δ = P L³/(E I0) · [ (1+β)² ln(1+β) − 2β(1+β) + ((1+β)² − 1)/2 ] / β³,
/// β = r − 1.
#[test]
fn cantilever_linear_iz_closed_form() {
    let (l, p, i0, r): (f64, f64, f64, f64) = (4.0, 10.0e3, 2.0e-5, 0.25);
    let beta: f64 = r - 1.0;
    let b1 = 1.0 + beta;
    let integral = (b1 * b1 * b1.ln() - 2.0 * beta * b1 + (b1 * b1 - 1.0) / 2.0) / beta.powi(3);
    let expect = p * l.powi(3) / (E * i0) * integral;

    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    let si = sec(1e-2, 1e-4, i0, 1e-6);
    let sj = sec(1e-2, 1e-4, r * i0, 1e-6);
    let e = m.add_member(n0, n1, si, [0.0, 1.0, 0.0]).unwrap();
    m.set_member_taper(
        e,
        Some(Taper3D {
            section_j: sj,
            var_y: TaperVariation::Linear,
            var_z: TaperVariation::Linear,
        }),
    )
    .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, p, 0.0, 0.0, 0.0, 0.0).unwrap();
    let res = m.solve().unwrap();
    let v = res.displacement(n1, Dof3D::Uy).unwrap();
    assert!(rel(v, expect) < 1e-9, "tip {v} vs closed form {expect}");
    // Prismatic with I0 would give P L³/3EI — the taper must be softer.
    assert!(v > p * l.powi(3) / (3.0 * E * i0));
}

/// One tapered element vs. a fine chain of prismatic elements (midpoint
/// properties): both converge to the same Euler–Bernoulli answer.
#[test]
fn tapered_element_matches_fine_prismatic_subdivision() {
    let l = 6.0;
    let si = sec(2.0e-2, 8.0e-4, 1.5e-4, 3.0e-6);
    let sj = sec(1.0e-2, 1.0e-4, 0.5e-4, 1.0e-6);
    let taper = Taper3D {
        section_j: sj,
        var_y: TaperVariation::Cubic,
        var_z: TaperVariation::Parabolic,
    };

    // Single tapered element, fixed–fixed, uniform loads in y and z + axial.
    let mut a = FrameModel3D::new();
    let a0 = a.add_node(0.0, 0.0, 0.0).unwrap();
    let a1 = a.add_node(l, 0.0, 0.0).unwrap();
    let e = a.add_member(a0, a1, si, [0.0, 1.0, 0.0]).unwrap();
    a.set_member_taper(e, Some(taper)).unwrap();
    a.fix_node(a0).unwrap();
    a.add_nodal_load(a1, 5e3, -8e3, 3e3, 1e3, 2e3, -4e3)
        .unwrap();
    a.add_uniform_y(e, -6e3).unwrap();
    a.add_uniform_z(e, 2e3).unwrap();
    let ra = a.solve().unwrap();

    let n = 200;
    let mut b = FrameModel3D::new();
    let nodes: Vec<usize> = (0..=n)
        .map(|k| b.add_node(l * k as f64 / n as f64, 0.0, 0.0).unwrap())
        .collect();
    for k in 0..n {
        let xi = (k as f64 + 0.5) / n as f64;
        let lin = |p: f64, q: f64| p + (q - p) * xi;
        let s = sec(
            lin(si.area(), sj.area()),
            taper.var_y.interpolate(si.iy(), sj.iy(), xi),
            taper.var_z.interpolate(si.iz(), sj.iz(), xi),
            lin(si.j(), sj.j()),
        );
        let m = b
            .add_member(nodes[k], nodes[k + 1], s, [0.0, 1.0, 0.0])
            .unwrap();
        b.add_uniform_y(m, -6e3).unwrap();
        b.add_uniform_z(m, 2e3).unwrap();
    }
    b.fix_node(nodes[0]).unwrap();
    b.add_nodal_load(nodes[n], 5e3, -8e3, 3e3, 1e3, 2e3, -4e3)
        .unwrap();
    let rb = b.solve().unwrap();
    for dof in Dof3D::ALL {
        let va = ra.displacement(a1, dof).unwrap();
        let vb = rb.displacement(nodes[n], dof).unwrap();
        assert!(
            rel(va, vb) < 2e-4,
            "{dof:?}: tapered {va} vs subdivided {vb}"
        );
    }
    // Reactions balance the loads.
    let ry = ra.reaction(a0, Dof3D::Uy).unwrap();
    assert!(rel(ry, 8e3 + 6e3 * l) < 1e-9, "Ry {ry}");
}

#[test]
fn fixed_fixed_tapered_beam_end_forces_balance_member_load() {
    let l = 5.0;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    let e = m
        .add_member(n0, n1, sec(1e-2, 4e-4, 2e-4, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.set_member_taper(
        e,
        Some(Taper3D {
            section_j: sec(1e-2, 1e-4, 5e-5, 1e-6),
            var_y: TaperVariation::Cubic,
            var_z: TaperVariation::Cubic,
        }),
    )
    .unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n1).unwrap();
    m.add_uniform_y(e, -10e3).unwrap();
    let r = m.solve().unwrap();
    let f = r.member_end_forces(e).unwrap();
    // Stiffer end attracts more moment.
    assert!(f[5].abs() > f[11].abs(), "Mz_i {} Mz_j {}", f[5], f[11]);
    assert!(rel(f[1] + f[7], 10e3 * l) < 1e-9);
    // Moment equilibrium about i: Mz_i + Mz_j + Fy_j·L − q L²/2 = 0.
    let eq = f[5] + f[11] + f[7] * l - 10e3 * l * l / 2.0;
    assert!(eq.abs() < 1e-6 * 10e3 * l * l, "moment residual {eq}");
}

#[test]
fn cantilever_tip_point_spring() {
    let (l, p, iz): (f64, f64, f64) = (3.0, 1.0e3, 1.0e-5);
    let kb = 3.0 * E * iz / l.powi(3);
    let ks = 2.0 * kb;
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, sec(1e-2, 1e-5, iz, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_point_spring(n1, [0.0, ks, 0.0, 0.0, 0.0, 0.0], SpringDirection::Linear)
        .unwrap();
    m.add_nodal_load(n1, 0.0, -p, 0.0, 0.0, 0.0, 0.0).unwrap();
    let v = m.solve().unwrap().displacement(n1, Dof3D::Uy).unwrap();
    assert!(rel(v, -p / (kb + ks)) < 1e-9, "{v}");
}

#[test]
fn elastic_link_axial_spring() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.fix_node(n0).unwrap();
    let k = [1.0e6, 2.0e6, 3.0e6, 4.0e5, 5.0e5, 6.0e5];
    m.add_link(Link3D::Elastic {
        node_i: n0,
        node_j: n1,
        k,
        ref_vec: [0.0, 1.0, 0.0],
        only: SpringDirection::Linear,
    })
    .unwrap();
    m.add_nodal_load(n1, 1.0e3, 0.0, 0.0, 2.0e2, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();
    assert!(rel(r.displacement(n1, Dof3D::Ux).unwrap(), 1.0e3 / 1.0e6) < 1e-9);
    assert!(rel(r.displacement(n1, Dof3D::Rx).unwrap(), 2.0e2 / 4.0e5) < 1e-9);
    // Shear spring at the midpoint: a transverse tip load is in equilibrium
    // (reaction = −load) and gives δ = P/SDy + P (L/2)² / SRz.
    let mut m2 = FrameModel3D::new();
    let a = m2.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m2.add_node(2.0, 0.0, 0.0).unwrap();
    m2.fix_node(a).unwrap();
    m2.add_link(Link3D::Elastic {
        node_i: a,
        node_j: b,
        k,
        ref_vec: [0.0, 1.0, 0.0],
        only: SpringDirection::Linear,
    })
    .unwrap();
    m2.add_nodal_load(b, 0.0, 1.0e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap();
    let r2 = m2.solve().unwrap();
    assert!(rel(r2.reaction(a, Dof3D::Uy).unwrap(), -1.0e3) < 1e-9);
    let expect = 1.0e3 / 2.0e6 + 1.0e3 * 1.0 * 1.0 / 6.0e5;
    let got = r2.displacement(b, Dof3D::Uy).unwrap();
    assert!(rel(got, expect) < 1e-9, "{got} vs {expect}");
}

#[test]
fn rigid_link_slave_follows_master() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(3.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(3.0, 0.8, 0.4).unwrap();
    m.add_member(n0, n1, sec(1e-2, 2e-5, 1e-5, 3e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_link(Link3D::Rigid {
        master: n1,
        slave: n2,
        dofs: [true; 6],
    })
    .unwrap();
    m.add_nodal_load(n2, 1.0e3, -2.0e3, 5.0e2, 0.0, 0.0, 0.0)
        .unwrap();
    let r = m.solve().unwrap();
    let d = |n, dof| r.displacement(n, dof).unwrap();
    let um = [d(n1, Dof3D::Ux), d(n1, Dof3D::Uy), d(n1, Dof3D::Uz)];
    let th = [d(n1, Dof3D::Rx), d(n1, Dof3D::Ry), d(n1, Dof3D::Rz)];
    let e = [0.0, 0.8, 0.4];
    let expect = [
        um[0] + th[1] * e[2] - th[2] * e[1],
        um[1] + th[2] * e[0] - th[0] * e[2],
        um[2] + th[0] * e[1] - th[1] * e[0],
    ];
    let us = [d(n2, Dof3D::Ux), d(n2, Dof3D::Uy), d(n2, Dof3D::Uz)];
    let scale = us.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    for k in 0..3 {
        assert!(
            (us[k] - expect[k]).abs() < 1e-5 * scale,
            "slave u[{k}] {} vs {}",
            us[k],
            expect[k]
        );
    }
    // Equivalent to loading the master with the transported force + moment.
    let mut m2 = FrameModel3D::new();
    let a = m2.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m2.add_node(3.0, 0.0, 0.0).unwrap();
    m2.add_member(a, b, sec(1e-2, 2e-5, 1e-5, 3e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m2.fix_node(a).unwrap();
    let f = [1.0e3, -2.0e3, 5.0e2];
    let mom = [
        e[1] * f[2] - e[2] * f[1],
        e[2] * f[0] - e[0] * f[2],
        e[0] * f[1] - e[1] * f[0],
    ];
    m2.add_nodal_load(b, f[0], f[1], f[2], mom[0], mom[1], mom[2])
        .unwrap();
    let r2 = m2.solve().unwrap();
    for dof in Dof3D::ALL {
        let (x, y) = (d(n1, dof), r2.displacement(b, dof).unwrap());
        assert!(
            (x - y).abs() < 1e-5 * y.abs().max(scale),
            "{dof:?} {x} vs {y}"
        );
    }
}

/// Cantilever with rigid end zones a at both ends (flexible length L):
/// δ_tip = δ_j + θ_j·a, δ_j = P L³/3EI + P a L²/2EI, θ_j = P L²/2EI + P a L/EI.
#[test]
fn rigid_end_offsets_cantilever() {
    let (l, a, p, iz): (f64, f64, f64, f64) = (3.0, 0.4, 2.0e3, 1.0e-5);
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l + 2.0 * a, 0.0, 0.0).unwrap();
    let e = m
        .add_member(n0, n1, sec(1e-2, 1e-5, iz, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.set_member_offsets(e, [[a, 0.0, 0.0], [-a, 0.0, 0.0]])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.add_nodal_load(n1, 0.0, p, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();
    let ei = E * iz;
    let dj = p * l.powi(3) / (3.0 * ei) + p * a * l * l / (2.0 * ei);
    let tj = p * l * l / (2.0 * ei) + p * a * l / ei;
    let v = r.displacement(n1, Dof3D::Uy).unwrap();
    assert!(rel(v, dj + tj * a) < 1e-9, "{v} vs {}", dj + tj * a);
    assert!(rel(r.displacement(n1, Dof3D::Rz).unwrap(), tj) < 1e-9);
    assert!(rel(r.reaction(n0, Dof3D::Rz).unwrap(), -p * (l + 2.0 * a)) < 1e-9);
}

#[test]
fn node_local_axes_support_and_load() {
    // Node 1's local x = global +Y.  A local-x support fixes global Uy, and a
    // local-x load is a global +Y force.
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(4.0, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, sec(1e-2, 1e-5, 2e-5, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.set_node_axes(n1, [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        .unwrap();
    m.fix_dof(n1, Dof3D::Ux, 0.0).unwrap(); // local x = global Y
    m.add_nodal_load(n1, 5.0e3, 0.0, 0.0, 0.0, 0.0, 0.0)
        .unwrap(); // +Y
    let r = m.solve().unwrap();
    assert!(r.displacement(n1, Dof3D::Uy).unwrap().abs() < 1e-14);
    assert!(rel(r.reaction(n1, Dof3D::Uy).unwrap(), -5.0e3) < 1e-9);
    // Inclined roller (45°): the displacement normal to the incline is zero.
    let mut m2 = FrameModel3D::new();
    let a = m2.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m2.add_node(4.0, 0.0, 0.0).unwrap();
    m2.add_member(a, b, sec(1e-2, 1e-5, 2e-5, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m2.fix_node(a).unwrap();
    let c = std::f64::consts::FRAC_1_SQRT_2;
    m2.set_node_axes(b, [[c, c, 0.0], [-c, c, 0.0], [0.0, 1.0, 0.0]])
        .unwrap();
    m2.fix_dof(b, Dof3D::Uy, 0.0).unwrap();
    m2.add_nodal_load(b, 0.0, -1.0e3, 0.0, 0.0, 0.0, 0.0)
        .unwrap(); // local −y
    let r2 = m2.solve().unwrap();
    let (ux, uy) = (
        r2.displacement(b, Dof3D::Ux).unwrap(),
        r2.displacement(b, Dof3D::Uy).unwrap(),
    );
    assert!((-c * ux + c * uy).abs() < 1e-12 * ux.abs().max(1e-12));
}

#[test]
fn support_settlement_prescribed_displacement() {
    // Propped cantilever, prop settles δ: R = 3EIδ/L³.
    let (l, iz, d): (f64, f64, f64) = (5.0, 1.0e-5, -0.01);
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, sec(1e-2, 1e-5, iz, 1e-6), [0.0, 1.0, 0.0])
        .unwrap();
    m.fix_node(n0).unwrap();
    m.fix_dof(n1, Dof3D::Uy, d).unwrap();
    m.fix_dof(n1, Dof3D::Uz, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Ux, 0.0).unwrap();
    m.fix_dof(n1, Dof3D::Rx, 0.0).unwrap();
    let r = m.solve().unwrap();
    assert!(
        rel(
            r.reaction(n1, Dof3D::Uy).unwrap(),
            3.0 * E * iz * d / l.powi(3)
        ) < 1e-9
    );
}
