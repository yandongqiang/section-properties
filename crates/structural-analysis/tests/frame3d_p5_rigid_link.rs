//! Civil NX P5: exact rigid-link (master–slave) constraints.
//!
//! The slave DOFs are eliminated (`K_r = Cᵀ K C`) instead of the P4 penalty
//! springs, so closed-form results are reproduced to round-off and the
//! reduced matrix carries no artificial 10⁶ stiffness.

use structural_analysis::{Dof3D, FrameModel3D, FrameSection3D, Link3D};

const E: f64 = 2.0e11;
const G: f64 = 8.0e10;
const IZ: f64 = 1.0e-5;
const IY: f64 = 2.0e-5;

fn sec() -> FrameSection3D {
    FrameSection3D::new(E, G, 1.0e-2, IY, IZ, 3.0e-6).unwrap()
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

/// Cantilever (length L along x) with a rigid arm of length e beyond the tip:
/// load P (global y) at the slave.  Tip of the beam sees P and M = P·e.
///   v_m = P L³/3EI + P e L²/2EI,   θ_m = P L²/2EI + P e L/EI,
///   v_s = v_m + θ_m·e,  support: R_y = −P, M_z = −P (L + e).
#[test]
fn cantilever_with_rigid_arm_matches_closed_form() {
    let (l, e, p) = (3.0, 0.8, 2.5e3);
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(l, 0.0, 0.0).unwrap();
    let n2 = m.add_node(l + e, 0.0, 0.0).unwrap();
    m.add_member(n0, n1, sec(), [0.0, 1.0, 0.0]).unwrap();
    m.fix_node(n0).unwrap();
    m.add_link(Link3D::Rigid {
        master: n1,
        slave: n2,
        dofs: [true; 6],
    })
    .unwrap();
    m.add_nodal_load(n2, 0.0, p, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();

    let ei = E * IZ;
    let vm = p * l.powi(3) / (3.0 * ei) + p * e * l * l / (2.0 * ei);
    let tm = p * l * l / (2.0 * ei) + p * e * l / ei;
    let vs = vm + tm * e;
    let d = |n, dof| r.displacement(n, dof).unwrap();
    eprintln!(
        "closed form rel. errors: v_m {:.1e}, θ_m {:.1e}, v_s {:.1e}",
        rel(d(n1, Dof3D::Uy), vm),
        rel(d(n1, Dof3D::Rz), tm),
        rel(d(n2, Dof3D::Uy), vs)
    );
    assert!(
        rel(d(n1, Dof3D::Uy), vm) < 1e-10,
        "v_m {} vs {vm}",
        d(n1, Dof3D::Uy)
    );
    assert!(rel(d(n1, Dof3D::Rz), tm) < 1e-10);
    assert!(
        rel(d(n2, Dof3D::Uy), vs) < 1e-10,
        "v_s {} vs {vs}",
        d(n2, Dof3D::Uy)
    );
    assert!(rel(d(n2, Dof3D::Rz), tm) < 1e-10);
    assert!(rel(r.reaction(n0, Dof3D::Uy).unwrap(), -p) < 1e-10);
    assert!(rel(r.reaction(n0, Dof3D::Rz).unwrap(), -p * (l + e)) < 1e-10);
    // The beam's tip end forces carry P and P·e.
    let f = r.member_end_forces(0).unwrap();
    assert!(rel(f[7].abs(), p) < 1e-10, "Vy_j {}", f[7]);
    assert!(rel(f[11].abs(), p * e) < 1e-10, "Mz_j {}", f[11]);
}

/// The exact constraint equals the limit of an ever stiffer beam arm.
#[test]
fn equals_very_stiff_beam_limit() {
    let build = |rigid: bool, factor: f64| {
        let mut m = FrameModel3D::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(4.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(4.0, 0.6, 0.9).unwrap();
        m.add_member(n0, n1, sec(), [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(n0).unwrap();
        if rigid {
            m.add_link(Link3D::Rigid {
                master: n1,
                slave: n2,
                dofs: [true; 6],
            })
            .unwrap();
        } else {
            let s = FrameSection3D::new(E * factor, G * factor, 1.0e-2, IY, IZ, 3.0e-6).unwrap();
            m.add_member(n1, n2, s, [1.0, 0.0, 0.0]).unwrap();
        }
        m.add_nodal_load(n2, 1.2e3, -2.0e3, 7.0e2, 3.0e2, -1.0e2, 4.0e2)
            .unwrap();
        m.solve().unwrap()
    };
    let exact = build(true, 0.0);
    let scale = Dof3D::ALL
        .iter()
        .map(|&d| exact.displacement(2, d).unwrap().abs())
        .fold(0.0, f64::max);
    let mut last = f64::INFINITY;
    for factor in [1.0e2, 1.0e4, 1.0e6] {
        let stiff = build(false, factor);
        let err = Dof3D::ALL
            .iter()
            .flat_map(|&d| [1usize, 2].map(|n| (n, d)))
            .map(|(n, d)| {
                (exact.displacement(n, d).unwrap() - stiff.displacement(n, d).unwrap()).abs()
            })
            .fold(0.0, f64::max)
            / scale;
        eprintln!("stiff-beam factor {factor:.0e}: max rel. displacement error {err:.3e}");
        assert!(
            err < last,
            "not converging: factor {factor} err {err} (prev {last})"
        );
        last = err;
    }
    assert!(last < 1e-5, "stiff-beam limit error {last}");
    for d in Dof3D::ALL {
        let (a, b) = (
            exact.reaction(0, d).unwrap(),
            build(false, 1.0e6).reaction(0, d).unwrap(),
        );
        assert!(
            (a - b).abs() <= 1e-5 * a.abs().max(1.0),
            "reaction {d:?}: {a} vs {b}"
        );
    }
}

/// No artificial stiffness: with the slave far stiffer-coupled than any
/// element the exact result is unchanged by element stiffness scaling
/// (a penalty would leave an O(1/penalty) error); global equilibrium holds.
#[test]
fn well_conditioned_and_in_equilibrium() {
    for scale in [1.0, 1.0e6] {
        let mut m = FrameModel3D::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(5.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(5.0, 0.0, 2.0).unwrap();
        let s = FrameSection3D::new(E * scale, G * scale, 1.0e-2, IY, IZ, 3.0e-6).unwrap();
        m.add_member(n0, n1, s, [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(n0).unwrap();
        m.add_link(Link3D::Rigid {
            master: n1,
            slave: n2,
            dofs: [true; 6],
        })
        .unwrap();
        let f = [1.0e3, 2.0e3, -3.0e3];
        m.add_nodal_load(n2, f[0], f[1], f[2], 0.0, 0.0, 0.0)
            .unwrap();
        let r = m.solve().unwrap();
        // ΣF + R = 0 and ΣM about origin + M_R = 0.
        let rf = [Dof3D::Ux, Dof3D::Uy, Dof3D::Uz].map(|d| r.reaction(n0, d).unwrap());
        let rm = [Dof3D::Rx, Dof3D::Ry, Dof3D::Rz].map(|d| r.reaction(n0, d).unwrap());
        let x = [5.0, 0.0, 2.0];
        let mf = [
            x[1] * f[2] - x[2] * f[1],
            x[2] * f[0] - x[0] * f[2],
            x[0] * f[1] - x[1] * f[0],
        ];
        for k in 0..3 {
            assert!(
                (rf[k] + f[k]).abs() < 1e-9 * 3.0e3,
                "force eq {k}: {}",
                rf[k] + f[k]
            );
            assert!(
                (rm[k] + mf[k]).abs() < 1e-9 * 1.0e4,
                "moment eq {k}: {}",
                rm[k] + mf[k]
            );
        }
        // Slave reactions are internal link forces, reported as zero.
        for d in Dof3D::ALL {
            assert_eq!(r.reaction(n2, d).unwrap(), 0.0);
        }
    }
}

/// Partial coupling (Civil NX DOF check boxes): only DX coupled — the slave
/// x-translation follows u_x + θ_y·e_z − θ_z·e_y, the other DOFs are free.
#[test]
fn partial_dof_coupling() {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(0.0, 0.0, 3.0).unwrap(); // column top (master)
    let n2 = m.add_node(4.0, 0.0, 0.0).unwrap();
    let n3 = m.add_node(4.0, 0.0, 3.0).unwrap(); // second column top (slave)
    m.add_member(n0, n1, sec(), [1.0, 0.0, 0.0]).unwrap();
    m.add_member(n2, n3, sec(), [1.0, 0.0, 0.0]).unwrap();
    m.fix_node(n0).unwrap();
    m.fix_node(n2).unwrap();
    let mut dofs = [false; 6];
    dofs[0] = true;
    m.add_link(Link3D::Rigid {
        master: n1,
        slave: n3,
        dofs,
    })
    .unwrap();
    let p = 1.0e4;
    m.add_nodal_load(n1, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();
    let d = |n, dof| r.displacement(n, dof).unwrap();
    // e = (4, 0, 0): u_s,x = u_m,x + θ_y·0 − θ_z·0.
    assert!((d(n3, Dof3D::Ux) - d(n1, Dof3D::Ux)).abs() < 1e-14);
    // Two identical cantilevers share the load: P/2 each, δ = (P/2) h³ / 3EI.
    // Bending in x–z about y; member local axes give EI = E·Iz or E·Iy
    // depending on ref vector — compare the two columns instead.
    assert!(rel(r.reaction(n0, Dof3D::Ux).unwrap(), -p / 2.0) < 1e-10);
    assert!(rel(r.reaction(n2, Dof3D::Ux).unwrap(), -p / 2.0) < 1e-10);
    // Rotations are not coupled: the slave column rotates on its own and
    // equals the master's (same stiffness, same shear) — but its DZ / RX
    // DOFs remain free (no load there → zero).
    assert!(d(n3, Dof3D::Uz).abs() < 1e-15);
    assert!(rel(d(n3, Dof3D::Ry), d(n1, Dof3D::Ry)) < 1e-10);
}

/// Chain A → B → C equals direct A → C coupling; cycles and double slaves
/// are rejected with clear errors.
#[test]
fn chains_and_conflicts() {
    let build = |chain: bool| {
        let mut m = FrameModel3D::new();
        let a = m.add_node(0.0, 0.0, 0.0).unwrap();
        let b = m.add_node(3.0, 0.0, 0.0).unwrap();
        let c = m.add_node(3.5, 0.5, 0.0).unwrap();
        let d = m.add_node(3.5, 0.5, 1.0).unwrap();
        m.add_member(a, b, sec(), [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(a).unwrap();
        m.add_link(Link3D::Rigid {
            master: b,
            slave: c,
            dofs: [true; 6],
        })
        .unwrap();
        let master_of_d = if chain { c } else { b };
        m.add_link(Link3D::Rigid {
            master: master_of_d,
            slave: d,
            dofs: [true; 6],
        })
        .unwrap();
        m.add_nodal_load(d, 1.0e3, 2.0e3, 3.0e3, 0.0, 0.0, 0.0)
            .unwrap();
        m.solve().unwrap()
    };
    let (x, y) = (build(true), build(false));
    for n in 0..4 {
        for dof in Dof3D::ALL {
            let (p, q) = (
                x.displacement(n, dof).unwrap(),
                y.displacement(n, dof).unwrap(),
            );
            assert!(
                (p - q).abs() <= 1e-12 * q.abs().max(1e-6),
                "node {n} {dof:?}: {p} vs {q}"
            );
        }
    }

    // Cycle.
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(1.0, 0.0, 0.0).unwrap();
    m.add_link(Link3D::Rigid {
        master: a,
        slave: b,
        dofs: [true; 6],
    })
    .unwrap();
    m.add_link(Link3D::Rigid {
        master: b,
        slave: a,
        dofs: [true; 6],
    })
    .unwrap();
    let err = format!("{:?}", m.solve().unwrap_err());
    assert!(err.contains("cycle"), "{err}");

    // Same slave DOF constrained twice.
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(1.0, 0.0, 0.0).unwrap();
    let c = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.fix_node(a).unwrap();
    m.fix_node(c).unwrap();
    m.add_link(Link3D::Rigid {
        master: a,
        slave: b,
        dofs: [true; 6],
    })
    .unwrap();
    m.add_link(Link3D::Rigid {
        master: c,
        slave: b,
        dofs: [true; 6],
    })
    .unwrap();
    let err = format!("{:?}", m.solve().unwrap_err());
    assert!(err.contains("more than one rigid link"), "{err}");

    // Restrained slave DOF.
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(1.0, 0.0, 0.0).unwrap();
    m.fix_node(a).unwrap();
    m.fix_node(b).unwrap();
    m.add_link(Link3D::Rigid {
        master: a,
        slave: b,
        dofs: [true; 6],
    })
    .unwrap();
    let err = format!("{:?}", m.solve().unwrap_err());
    assert!(err.contains("restrained"), "{err}");
}

/// A slave with node local axes: full coupling works through the node
/// frames; a partial translation mask is rejected.
#[test]
fn slave_with_node_local_axes() {
    let build = |axes: bool| {
        let mut m = FrameModel3D::new();
        let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
        let n1 = m.add_node(3.0, 0.0, 0.0).unwrap();
        let n2 = m.add_node(3.0, 1.0, 0.0).unwrap();
        m.add_member(n0, n1, sec(), [0.0, 1.0, 0.0]).unwrap();
        m.fix_node(n0).unwrap();
        if axes {
            let c = 30f64.to_radians().cos();
            let s = 30f64.to_radians().sin();
            m.set_node_axes(n2, [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
                .unwrap();
            m.set_node_axes(n1, [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
                .unwrap();
        }
        m.add_link(Link3D::Rigid {
            master: n1,
            slave: n2,
            dofs: [true; 6],
        })
        .unwrap();
        // Same physical load: global (0, 1000, 0) at n2.
        if axes {
            let c = 30f64.to_radians().cos();
            let s = 30f64.to_radians().sin();
            m.add_nodal_load(n2, 1.0e3 * s, 1.0e3 * c, 0.0, 0.0, 0.0, 0.0)
                .unwrap();
        } else {
            m.add_nodal_load(n2, 0.0, 1.0e3, 0.0, 0.0, 0.0, 0.0)
                .unwrap();
        }
        m
    };
    let (a, b) = (build(true).solve().unwrap(), build(false).solve().unwrap());
    for n in 0..3 {
        for dof in Dof3D::ALL {
            let (p, q) = (
                a.displacement(n, dof).unwrap(),
                b.displacement(n, dof).unwrap(),
            );
            assert!(
                (p - q).abs() <= 1e-10 * q.abs().max(1e-6),
                "node {n} {dof:?}: {p} vs {q}"
            );
        }
    }
    let mut dofs = [true; 6];
    dofs[1] = false;
    let mut m2 = FrameModel3D::new();
    let x = m2.add_node(0.0, 0.0, 0.0).unwrap();
    let y = m2.add_node(1.0, 0.0, 0.0).unwrap();
    m2.fix_node(x).unwrap();
    m2.set_node_axes(y, [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        .unwrap();
    m2.add_link(Link3D::Rigid {
        master: x,
        slave: y,
        dofs,
    })
    .unwrap();
    let err = format!("{:?}", m2.solve().unwrap_err());
    assert!(err.contains("node local axes"), "{err}");
}
