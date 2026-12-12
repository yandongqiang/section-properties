//! Timoshenko (shear-flexible) 3-D frame element: effective shear areas on
//! [`FrameSection3D::with_shear_areas`] against closed forms.

use std::f64::consts::PI;
use structural_analysis::{
    Dof3D, EigenOptions, FrameModel3D, FrameSection3D, MassInput, Taper3D, TaperVariation,
    modal_analysis,
};

const E: f64 = 3.0e10;
const G: f64 = 1.25e10;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

/// Solid rectangle b × h (h along local z): A, Iy (about y, bending in
/// x–z), Iz, J, κ = 5/6.
fn rect(b: f64, h: f64) -> (FrameSection3D, f64, f64, f64) {
    let a = b * h;
    let iy = b * h.powi(3) / 12.0;
    let iz = h * b.powi(3) / 12.0;
    let s = FrameSection3D::new(E, G, a, iy, iz, 0.2 * a * b * b).unwrap();
    (s, a, iy, iz)
}

fn cantilever(n: usize, l: f64, s: FrameSection3D) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    for i in 0..=n {
        m.add_node(l * i as f64 / n as f64, 0.0, 0.0).unwrap();
    }
    for i in 0..n {
        m.add_member(i, i + 1, s, [0.0, 1.0, 0.0]).unwrap();
    }
    m.fix_node(0).unwrap();
    m
}

/// Deep cantilever (L/h = 2): tip load in local y and z, one element and
/// four elements, δ = P L³ / (3 E I) + P L / (G As).
#[test]
fn deep_cantilever_tip_deflection_matches_timoshenko_closed_form() {
    let (l, b, h, p): (f64, f64, f64, f64) = (2.0, 0.5, 1.0, 1.0e5);
    let (s0, a, iy, iz) = rect(b, h);
    let k = 5.0 / 6.0;
    let s = s0.with_shear_areas(k * a, k * a).unwrap();
    let dz = p * l.powi(3) / (3.0 * E * iy) + p * l / (G * k * a);
    let dy = p * l.powi(3) / (3.0 * E * iz) + p * l / (G * k * a);
    for n in [1usize, 4] {
        let mut m = cantilever(n, l, s);
        m.add_nodal_load(n, 0.0, p, p, 0.0, 0.0, 0.0).unwrap();
        let r = m.solve().unwrap();
        let (uy, uz) = (
            r.displacement(n, Dof3D::Uy).unwrap(),
            r.displacement(n, Dof3D::Uz).unwrap(),
        );
        assert!(rel(uy, dy) < 1e-10, "n={n} uy {uy} vs {dy}");
        assert!(rel(uz, dz) < 1e-10, "n={n} uz {uz} vs {dz}");
        // Shear part is significant for this deep member.
        let eb = p * l.powi(3) / (3.0 * E * iy);
        assert!(uz / eb > 1.15, "shear share {}", uz / eb);
        // Tip rotation is the bending one only (shear does not rotate the
        // section): θ = P L² / (2 E I).
        let ry = r.displacement(n, Dof3D::Ry).unwrap();
        assert!(rel(ry.abs(), p * l * l / (2.0 * E * iy)) < 1e-10, "ry {ry}");
    }
}

/// Slender limit: the Timoshenko answer tends to Euler–Bernoulli as
/// 1 + 3 E I / (G As L²); zero shear areas are bit-identical to the
/// Euler–Bernoulli element.
#[test]
fn slender_limit_tends_to_euler_bernoulli() {
    let (b, h, p): (f64, f64, f64) = (0.3, 0.6, 1.0e3);
    let (s0, a, iy, _) = rect(b, h);
    let k = 5.0 / 6.0;
    let mut prev = f64::INFINITY;
    for slender in [5.0, 20.0, 100.0, 1000.0] {
        let l = slender * h;
        let mut eb = cantilever(4, l, s0);
        eb.add_nodal_load(4, 0.0, 0.0, p, 0.0, 0.0, 0.0).unwrap();
        let mut ti = cantilever(4, l, s0.with_shear_areas(k * a, k * a).unwrap());
        ti.add_nodal_load(4, 0.0, 0.0, p, 0.0, 0.0, 0.0).unwrap();
        let ue = eb.solve().unwrap().displacement(4, Dof3D::Uz).unwrap();
        let ut = ti.solve().unwrap().displacement(4, Dof3D::Uz).unwrap();
        let ratio = ut / ue;
        let expect = 1.0 + 3.0 * E * iy / (G * k * a * l * l);
        assert!(
            rel(ratio, expect) < 1e-9,
            "L/h {slender}: {ratio} vs {expect}"
        );
        assert!(ratio < prev);
        prev = ratio;
    }
    assert!(prev - 1.0 < 1e-5);
    // Zero shear areas: identical matrices.
    let k0 = cantilever(1, 3.0, s0)
        .member(0)
        .unwrap()
        .local_stiffness((0.0, 0.0, 0.0), (3.0, 0.0, 0.0))
        .unwrap();
    let k1 = cantilever(1, 3.0, s0.with_shear_areas(0.0, 0.0).unwrap())
        .member(0)
        .unwrap()
        .local_stiffness((0.0, 0.0, 0.0), (3.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(k0, k1);
}

/// Fixed–fixed beam under a uniform load: midspan
/// δ = q L⁴ / (384 E I) + q L² / (8 G As); end moments q L² / 12 are not
/// affected by shear (symmetric load).
#[test]
fn fixed_fixed_uniform_load_midspan() {
    let (l, b, h, q): (f64, f64, f64, f64) = (3.0, 0.4, 1.0, -2.0e5);
    let (s0, a, iy, _) = rect(b, h);
    let k = 5.0 / 6.0;
    let s = s0.with_shear_areas(k * a, k * a).unwrap();
    let mut m = FrameModel3D::new();
    for i in 0..=2 {
        m.add_node(l * i as f64 / 2.0, 0.0, 0.0).unwrap();
    }
    for i in 0..2 {
        let e = m.add_member(i, i + 1, s, [0.0, 1.0, 0.0]).unwrap();
        m.add_uniform_z(e, q).unwrap();
    }
    m.fix_node(0).unwrap();
    m.fix_node(2).unwrap();
    let r = m.solve().unwrap();
    let w = r.displacement(1, Dof3D::Uz).unwrap();
    let expect = q * l.powi(4) / (384.0 * E * iy) + q * l * l / (8.0 * G * k * a);
    assert!(rel(w, expect) < 1e-10, "w {w} vs {expect}");
    let f = r.member_end_forces(0).unwrap();
    assert!(
        rel(f[4].abs(), q.abs() * l * l / 12.0) < 1e-10,
        "M_end {}",
        f[4]
    );
}

/// A point load inside one element gives the same nodal results as the
/// element split at the load (consistent Timoshenko equivalent loads).
#[test]
fn point_load_inside_element_matches_split_element() {
    let (l, b, h, p): (f64, f64, f64, f64) = (2.5, 0.4, 1.2, -1.0e5);
    let (s0, a, _, _) = rect(b, h);
    let s = s0.with_shear_areas(0.8 * a, 0.7 * a).unwrap();
    let xi = 0.3;
    let mut one = FrameModel3D::new();
    one.add_node(0.0, 0.0, 0.0).unwrap();
    one.add_node(l, 0.0, 0.0).unwrap();
    let e = one.add_member(0, 1, s, [0.0, 1.0, 0.0]).unwrap();
    one.add_point_load(e, xi, 0.0, p, p).unwrap();
    one.fix_node(0).unwrap();
    one.fix_node(1).unwrap();
    let r1 = one.solve().unwrap();
    let mut two = FrameModel3D::new();
    two.add_node(0.0, 0.0, 0.0).unwrap();
    two.add_node(xi * l, 0.0, 0.0).unwrap();
    two.add_node(l, 0.0, 0.0).unwrap();
    two.add_member(0, 1, s, [0.0, 1.0, 0.0]).unwrap();
    two.add_member(1, 2, s, [0.0, 1.0, 0.0]).unwrap();
    two.add_nodal_load(1, 0.0, p, p, 0.0, 0.0, 0.0).unwrap();
    two.fix_node(0).unwrap();
    two.fix_node(2).unwrap();
    let r2 = two.solve().unwrap();
    let f1 = r1.member_end_forces(0).unwrap();
    let (fa, fb) = (
        r2.member_end_forces(0).unwrap(),
        r2.member_end_forces(1).unwrap(),
    );
    for k in 0..6 {
        let scale = p.abs() * l;
        assert!(
            (f1[k] - fa[k]).abs() < 1e-8 * scale,
            "i-end {k}: {} vs {}",
            f1[k],
            fa[k]
        );
        assert!(
            (f1[6 + k] - fb[6 + k]).abs() < 1e-8 * scale,
            "j-end {k}: {} vs {}",
            f1[6 + k],
            fb[6 + k]
        );
    }
}

/// Simply supported deep beam (L/h = 4): bending frequencies against the
/// Timoshenko shear beam without rotary inertia,
/// ω_n = ω_EB,n / √(1 + (nπ/L)² E I / (κ G A)).
#[test]
fn deep_simply_supported_beam_frequencies() {
    let (l, b, h, rho): (f64, f64, f64, f64) = (4.0, 0.3, 1.0, 2500.0);
    let (s0, a, _, iz0) = rect(h, b); // bending about local z with depth h along y
    let _ = iz0;
    let iz = b * h.powi(3) / 12.0;
    let s0 = FrameSection3D::new(E, G, a, s0.iy(), iz, s0.j()).unwrap();
    let k = 5.0 / 6.0;
    let n = 32;
    let build = |s: FrameSection3D| {
        let mut m = FrameModel3D::new();
        for i in 0..=n {
            let id = m.add_node(l * i as f64 / n as f64, 0.0, 0.0).unwrap();
            m.fix_dof(id, Dof3D::Uz, 0.0).unwrap();
            m.fix_dof(id, Dof3D::Rx, 0.0).unwrap();
            m.fix_dof(id, Dof3D::Ry, 0.0).unwrap();
        }
        for i in 0..n {
            m.add_member(i, i + 1, s, [0.0, 1.0, 0.0]).unwrap();
        }
        m.fix_dof(0, Dof3D::Ux, 0.0).unwrap();
        m.fix_dof(0, Dof3D::Uy, 0.0).unwrap();
        m.fix_dof(n, Dof3D::Uy, 0.0).unwrap();
        m
    };
    let mass = |m: &FrameModel3D| MassInput {
        member_line_mass: vec![rho * a; m.n_members()],
        consistent: true,
        directions: [true; 3],
        nodal: Vec::new(),
    };
    let bending = |r: &structural_analysis::ModalResult| -> Vec<f64> {
        (0..r.omega.len())
            .filter(|&i| {
                let sh = &r.shapes[i];
                let uy: f64 = sh.iter().skip(1).step_by(6).map(|v| v * v).sum();
                let ux: f64 = sh.iter().step_by(6).map(|v| v * v).sum();
                uy > ux
            })
            .map(|i| r.omega[i])
            .collect()
    };
    let ti = build(s0.with_shear_areas(k * a, k * a).unwrap());
    let rt = modal_analysis(&ti, &mass(&ti), 6, EigenOptions::default()).unwrap();
    let eb = build(s0);
    let re = modal_analysis(&eb, &mass(&eb), 6, EigenOptions::default()).unwrap();
    let (wt, we) = (bending(&rt), bending(&re));
    for mode in 1..=3usize {
        let kn = mode as f64 * PI / l;
        let w_eb = kn * kn * (E * iz / (rho * a)).sqrt();
        let w_ti = w_eb / (1.0 + kn * kn * E * iz / (k * G * a)).sqrt();
        assert!(
            rel(we[mode - 1], w_eb) < 2e-3,
            "EB mode {mode}: {} vs {w_eb}",
            we[mode - 1]
        );
        assert!(
            rel(wt[mode - 1], w_ti) < 2e-3,
            "Timoshenko mode {mode}: {} vs {w_ti}",
            wt[mode - 1]
        );
        assert!(wt[mode - 1] < we[mode - 1]);
    }
}

/// Tapered member with shear: constant I, shear area linear from As₀ to
/// r·As₀: δ = P L³ / (3 E I) + P L ln r / (G As₀ (r − 1)).
#[test]
fn tapered_shear_area_cantilever_closed_form() {
    let (l, p, r): (f64, f64, f64) = (2.0, 1.0e5, 0.4);
    let (s0, a, iy, _) = rect(0.5, 1.0);
    let as0 = 0.8 * a;
    let si = s0.with_shear_areas(as0, as0).unwrap();
    let sj = s0.with_shear_areas(r * as0, r * as0).unwrap();
    let mut m = FrameModel3D::new();
    m.add_node(0.0, 0.0, 0.0).unwrap();
    m.add_node(l, 0.0, 0.0).unwrap();
    let e = m.add_member(0, 1, si, [0.0, 1.0, 0.0]).unwrap();
    m.set_member_taper(
        e,
        Some(Taper3D {
            section_j: sj,
            var_y: TaperVariation::Linear,
            var_z: TaperVariation::Linear,
        }),
    )
    .unwrap();
    m.fix_node(0).unwrap();
    m.add_nodal_load(1, 0.0, 0.0, p, 0.0, 0.0, 0.0).unwrap();
    let w = m.solve().unwrap().displacement(1, Dof3D::Uz).unwrap();
    let expect = p * l.powi(3) / (3.0 * E * iy) + p * l * r.ln() / (G * as0 * (r - 1.0));
    assert!(rel(w, expect) < 1e-9, "w {w} vs {expect}");
}
