//! Civil NX P5: thermal (imposed strain / curvature) and partial-span
//! trapezoidal member loads against closed-form results.

use structural_analysis::{Dof3D, FrameModel3D, FrameSection3D, Taper3D, TaperVariation};

const E: f64 = 2.0e11;
const G: f64 = 8.0e10;
const A: f64 = 1.0e-2;
const IZ: f64 = 1.0e-5;
const IY: f64 = 2.0e-5;
const L: f64 = 5.0;

fn sec() -> FrameSection3D {
    FrameSection3D::new(E, G, A, IY, IZ, 3.0e-6).unwrap()
}

fn close(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol * b.abs().max(1.0e-30) || (a - b).abs() < 1e-14
}

fn beam(fix_j: bool) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(L, 0.0, 0.0).unwrap();
    m.add_member(a, b, sec(), [0.0, 1.0, 0.0]).unwrap();
    m.fix_node(a).unwrap();
    if fix_j {
        m.fix_node(b).unwrap();
    }
    m
}

/// Restrained bar heated uniformly: N = −EA·αΔT (compression), no motion.
#[test]
fn fixed_fixed_bar_uniform_temperature() {
    let eps = 1.2e-5 * 30.0;
    let mut m = beam(true);
    m.add_thermal_load(0, eps, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();
    let f = r.member_end_forces(0).unwrap();
    // End forces on the member: pushed inward at both ends.
    assert!(close(f[0], E * A * eps, 1e-12), "f0 {}", f[0]);
    assert!(close(f[6], -E * A * eps, 1e-12));
    assert!(f[1].abs() < 1e-6 && f[5].abs() < 1e-6);
    assert!(r.displacements.iter().all(|u| u.abs() < 1e-15));
    let ri = r.reaction(0, Dof3D::Ux).unwrap();
    let rj = r.reaction(1, Dof3D::Ux).unwrap();
    assert!(close(ri.abs(), E * A * eps, 1e-12) && (ri + rj).abs() < 1e-6 * ri.abs());
}

/// A free (cantilever) member takes its free thermal deformation with
/// zero internal force: u = εL, v = κz·L²/2, θz = κz·L, w = −κy·L²/2,
/// θy = κy·L.
#[test]
fn cantilever_takes_free_thermal_deformation() {
    let (eps, kz, ky) = (3.6e-4, -2.4e-4, 1.5e-4);
    for tapered in [false, true] {
        let mut m = beam(false);
        if tapered {
            let sj = FrameSection3D::new(E, G, 0.4 * A, 0.3 * IY, 0.2 * IZ, 1.0e-6).unwrap();
            m.set_member_taper(
                0,
                Some(Taper3D {
                    section_j: sj,
                    var_y: TaperVariation::Cubic,
                    var_z: TaperVariation::Parabolic,
                }),
            )
            .unwrap();
        }
        m.add_thermal_load(0, eps, kz, ky).unwrap();
        let r = m.solve().unwrap();
        let d = |dof| r.displacement(1, dof).unwrap();
        let tol = 1e-9;
        assert!(
            close(d(Dof3D::Ux), eps * L, tol),
            "tapered={tapered} ux {}",
            d(Dof3D::Ux)
        );
        assert!(
            close(d(Dof3D::Uy), kz * L * L / 2.0, tol),
            "uy {}",
            d(Dof3D::Uy)
        );
        assert!(close(d(Dof3D::Rz), kz * L, tol));
        assert!(
            close(d(Dof3D::Uz), -ky * L * L / 2.0, tol),
            "uz {}",
            d(Dof3D::Uz)
        );
        assert!(close(d(Dof3D::Ry), ky * L, tol));
        let f = r.member_end_forces(0).unwrap();
        let scale = E * A * eps;
        assert!(
            f.iter().all(|v| v.abs() < 1e-7 * scale),
            "tapered={tapered} forces {f:?}"
        );
    }
}

/// Clamped beam with a linear temperature gradient: constant moment
/// M = EI·κ, no shear, no deflection.  Simply supported: no moment, end
/// rotations ∓κL/2.
#[test]
fn temperature_gradient_fixed_and_simply_supported() {
    let (alpha, dt, h) = (1.2e-5, 20.0, 0.5);
    let kz = -alpha * dt / h; // T(+y) hotter → sagging toward −y? v'' = κz
    let mut m = beam(true);
    m.add_thermal_load(0, 0.0, kz, 0.0).unwrap();
    let r = m.solve().unwrap();
    let f = r.member_end_forces(0).unwrap();
    assert!(close(f[5], E * IZ * kz, 1e-12), "Mz_i {}", f[5]);
    assert!(close(f[11], -E * IZ * kz, 1e-12));
    assert!(f[1].abs() < 1e-6 && f[7].abs() < 1e-6);

    let mut s = FrameModel3D::new();
    let a = s.add_node(0.0, 0.0, 0.0).unwrap();
    let b = s.add_node(L, 0.0, 0.0).unwrap();
    s.add_member(a, b, sec(), [0.0, 1.0, 0.0]).unwrap();
    s.pin_node(a).unwrap();
    s.fix_dof(a, Dof3D::Rx, 0.0).unwrap();
    s.fix_dof(b, Dof3D::Uy, 0.0).unwrap();
    s.fix_dof(b, Dof3D::Uz, 0.0).unwrap();
    s.add_thermal_load(0, 0.0, kz, 0.0).unwrap();
    let r = s.solve().unwrap();
    assert!(close(
        r.displacement(a, Dof3D::Rz).unwrap(),
        -kz * L / 2.0,
        1e-10
    ));
    assert!(close(
        r.displacement(b, Dof3D::Rz).unwrap(),
        kz * L / 2.0,
        1e-10
    ));
    let f = r.member_end_forces(0).unwrap();
    assert!(f[5].abs() < 1e-6 && f[11].abs() < 1e-6, "{f:?}");
}

/// Full-span trapezoid equals the existing linear load exactly; a
/// partial-span trapezoid equals the limit of many point loads (prismatic
/// and tapered paths).
#[test]
fn trapezoid_loads_match_linear_and_point_load_limit() {
    let mut a = beam(true);
    a.add_trapezoid_load(0, 1, 0.0, 1.0, -3.0e3, -7.0e3)
        .unwrap();
    let mut b = beam(true);
    b.add_linear_y(0, -3.0e3, -7.0e3).unwrap();
    let (ra, rb) = (a.solve().unwrap(), b.solve().unwrap());
    let (fa, fb) = (
        ra.member_end_forces(0).unwrap(),
        rb.member_end_forces(0).unwrap(),
    );
    for k in 0..12 {
        assert!(
            (fa[k] - fb[k]).abs() < 1e-9 * 1e4,
            "k={k} {} vs {}",
            fa[k],
            fb[k]
        );
    }

    for tapered in [false, true] {
        for dir in 0..3 {
            let (x1, x2, q1, q2) = (0.2, 0.7, 4.0e3, -1.0e3);
            let mk = |m: &mut FrameModel3D| {
                if tapered {
                    let sj =
                        FrameSection3D::new(E, G, 0.5 * A, 0.4 * IY, 0.3 * IZ, 1.0e-6).unwrap();
                    m.set_member_taper(
                        0,
                        Some(Taper3D {
                            section_j: sj,
                            var_y: TaperVariation::Linear,
                            var_z: TaperVariation::Cubic,
                        }),
                    )
                    .unwrap();
                }
            };
            let mut t = beam(true);
            mk(&mut t);
            t.add_trapezoid_load(0, dir, x1, x2, q1, q2).unwrap();
            let mut p = beam(true);
            mk(&mut p);
            let n = 400;
            let h = (x2 - x1) / n as f64;
            for i in 0..n {
                let xi = x1 + (i as f64 + 0.5) * h;
                let q = q1 + (q2 - q1) * (xi - x1) / (x2 - x1);
                let f = q * h * L;
                let c = [0.0, 0.0, 0.0];
                let mut v = c;
                v[dir] = f;
                p.add_point_load(0, xi, v[0], v[1], v[2]).unwrap();
            }
            let (rt, rp) = (t.solve().unwrap(), p.solve().unwrap());
            let (ft, fp) = (
                rt.member_end_forces(0).unwrap(),
                rp.member_end_forces(0).unwrap(),
            );
            let scale = ft.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            for k in 0..12 {
                assert!(
                    (ft[k] - fp[k]).abs() < 2e-5 * scale,
                    "tapered={tapered} dir={dir} k={k}: {} vs {}",
                    ft[k],
                    fp[k]
                );
            }
        }
    }
}

/// Textbook fixed-end moments for a uniform load q over [a, b] of a
/// clamped beam: M_A = q/L²·∫ x(L−x)² dx, M_B = q/L²·∫ x²(L−x) dx.
#[test]
fn partial_uniform_load_fixed_end_moments() {
    let (a, b, q) = (1.0, 3.5, -6.0e3);
    let mut m = beam(true);
    m.add_trapezoid_load(0, 1, a / L, b / L, q, q).unwrap();
    let r = m.solve().unwrap();
    let f = r.member_end_forces(0).unwrap();
    let prim_a = |x: f64| L * L * x * x / 2.0 - 2.0 * L * x.powi(3) / 3.0 + x.powi(4) / 4.0;
    let prim_b = |x: f64| L * x.powi(3) / 3.0 - x.powi(4) / 4.0;
    let ma = q / (L * L) * (prim_a(b) - prim_a(a));
    let mb = q / (L * L) * (prim_b(b) - prim_b(a));
    // End force = −(equivalent load): Mz_i = −ma, Mz_j = +mb.
    assert!(close(f[5], -ma, 1e-10), "{} vs {}", f[5], -ma);
    assert!(close(f[11], mb, 1e-10), "{} vs {}", f[11], mb);
    // Shears balance the load.
    assert!(close(f[1] + f[7], -q * (b - a), 1e-10));
}

#[test]
fn invalid_trapezoid_rejected() {
    let mut m = beam(true);
    assert!(m.add_trapezoid_load(0, 1, 0.6, 0.4, 1.0, 1.0).is_err());
    assert!(m.add_trapezoid_load(0, 3, 0.1, 0.4, 1.0, 1.0).is_err());
    assert!(m.add_trapezoid_load(5, 1, 0.1, 0.4, 1.0, 1.0).is_err());
    assert!(m.add_thermal_load(0, f64::NAN, 0.0, 0.0).is_err());
}
