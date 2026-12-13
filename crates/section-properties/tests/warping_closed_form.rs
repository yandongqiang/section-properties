//! Closed-form checks for `WarpingProperties::try_from_section` (fast exact
//! pinned sparse solver, single FEM pass) plus a regression test for the
//! near-duplicate-vertex triangulation bug that dropped ~21 % of an RHS mesh.

use section_properties::geometry::{Point, Polygon};
use section_properties::mesh::MeshControl;
use section_properties::plastic::warping::WarpingProperties;
use section_properties::plastic::warping_fem::compute_fem_warping_solution;
use section_properties::section::Section;
use section_properties::section_library::ParametricSection;
use section_properties::section_library::primitive::{
    CircularHollowSection, CircularSection, RectangularSection,
};
use section_properties::section_library::steel::{
    ChannelSection, ISection, RectangularHollowSection,
};
use section_properties::section_properties::SectionProperties;

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs()
}

#[test]
fn solid_circle_j_matches_polar_moment() {
    // For a solid circle J = πr⁴/2 = A²/(2π); using the polygon's own area
    // removes the 64-gon discretisation error.
    let sec = CircularSection::new(0.25).build();
    let w = WarpingProperties::try_from_section(&sec, 0.3).unwrap();
    let a = sec.area();
    let j_exact = a * a / (2.0 * std::f64::consts::PI);
    eprintln!(
        "{}: w.j={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.j,
        j_exact,
        rel(w.j, j_exact)
    );
    assert!(rel(w.j, j_exact) < 2e-3, "J={} vs {}", w.j, j_exact);
    let j_circle = std::f64::consts::PI * 0.25f64.powi(4) / 2.0;
    eprintln!(
        "{}: w.j={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.j,
        j_circle,
        rel(w.j, j_circle)
    );
    assert!(rel(w.j, j_circle) < 5e-3, "J={} vs πr⁴/2={}", w.j, j_circle);
    // Shear centre at the centroid; Iw ≈ 0.
    assert!(w.shear_center.x.abs() < 1e-5 && w.shear_center.y.abs() < 1e-5);
    assert!(w.iw < 1e-9);
}

#[test]
fn solid_rectangle_j_matches_series_solution() {
    // a = 0.8 (long side), b = 0.4: J = a b³ [1/3 − 0.21 (b/a)(1 − b⁴/(12a⁴))]
    // (Roark; β ≈ 0.229 for a/b = 2).
    let sec = RectangularSection::new(0.4, 0.8).build();
    let w = WarpingProperties::try_from_section(&sec, 0.3).unwrap();
    let (a, b) = (0.8f64, 0.4f64);
    let j = a * b.powi(3) * (1.0 / 3.0 - 0.21 * (b / a) * (1.0 - b.powi(4) / (12.0 * a.powi(4))));
    eprintln!(
        "{}: w.j={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.j,
        j,
        rel(w.j, j)
    );
    assert!(rel(w.j, j) < 2e-3, "J={} vs {}", w.j, j);
    assert!(rel(w.j, 0.229 * a * b.powi(3)) < 5e-3);
}

#[test]
fn thin_tube_j_matches_closed_form() {
    let (ro, ri) = (0.1f64, 0.095f64);
    let sec = CircularHollowSection::new(ro, ri).build();
    let w = WarpingProperties::try_from_section(&sec, 0.3).unwrap();
    let j = std::f64::consts::PI / 2.0 * (ro.powi(4) - ri.powi(4));
    // 64-gon rings: allow 1 % for the polygonal approximation.
    eprintln!(
        "{}: w.j={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.j,
        j,
        rel(w.j, j)
    );
    assert!(rel(w.j, j) < 1e-2, "J={} vs {}", w.j, j);
}

#[test]
fn thin_channel_shear_centre_and_iw_match_thin_wall_theory() {
    // Thin-walled channel, uniform t. `ChannelSection` measures the flange
    // width from the inner web face, so the centreline flange length is
    // b' = b + t/2 and the centreline depth h' = h − t.
    // e (from web centreline) = 3b'²/(6b' + h');
    // Iw = t b'³ h'² (3b' + 2h') / (12 (6b' + h')).
    let (h, b, t) = (0.2f64, 0.08f64, 0.004f64);
    let sec = ChannelSection::new(h, b, t, t, 0.0, 0.0).build();
    let w = WarpingProperties::try_from_section(&sec, 0.3).unwrap();
    let (bp, hp) = (b + t / 2.0, h - t);
    // Web occupies x ∈ [0, t]; flanges extend to +x; shear centre lies on
    // the other side of the web.
    let e_fem = t / 2.0 - w.shear_center.x;
    let e = 3.0 * bp * bp / (6.0 * bp + hp);
    eprintln!(
        "{}: e_fem={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        e_fem,
        e,
        rel(e_fem, e)
    );
    assert!(rel(e_fem, e) < 2e-2, "e={} vs {}", e_fem, e);
    assert!(w.shear_center.y.abs() < 1e-4);
    let iw = t * bp.powi(3) * hp * hp * (3.0 * bp + 2.0 * hp) / (12.0 * (6.0 * bp + hp));
    eprintln!(
        "{}: w.iw={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.iw,
        iw,
        rel(w.iw, iw)
    );
    assert!(rel(w.iw, iw) < 5e-2, "Iw={} vs {}", w.iw, iw);
}

#[test]
fn i_section_iw_matches_flange_formula() {
    // Doubly symmetric I (no root radius): Iw ≈ If h'²/2, If = tf b³/12,
    // h' = h − tf (web contribution neglected in thin-wall theory).
    let (h, b, tw, tf) = (0.3f64, 0.15f64, 0.0071f64, 0.0107f64);
    let sec = ISection::new(h, b, tw, tf, 0.0).build();
    let w = WarpingProperties::try_from_section(&sec, 0.3).unwrap();
    let iw = tf * b.powi(3) / 12.0 * (h - tf).powi(2) / 2.0;
    eprintln!(
        "{}: w.iw={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        w.iw,
        iw,
        rel(w.iw, iw)
    );
    assert!(rel(w.iw, iw) < 4e-2, "Iw={} vs {}", w.iw, iw);
    let props = SectionProperties::from_section(&sec);
    assert!((w.shear_center.x - props.centroid.x).abs() < 1e-4);
    assert!((w.shear_center.y - props.centroid.y).abs() < 1e-4);
}

#[test]
fn rhs_mesh_covers_full_section_and_shear_centre_at_centroid() {
    // RHS 200×100×8: the rounded inner corners produced 1-ulp duplicate
    // vertices; the ear clipper fell back to a hull fan and the FE filter
    // then dropped ~21 % of the material (shear centre 38 mm off).
    let sec = RectangularHollowSection::from_designation("RHS200X100X8")
        .unwrap()
        .build();
    let props = SectionProperties::from_section(&sec);
    let sol = compute_fem_warping_solution(&sec, &props, 0.3, MeshControl::Normal).unwrap();
    let nodes = &sol.tri6_mesh.nodes;
    let mut area = 0.0;
    for e in &sol.tri6_mesh.elements {
        let (p0, p1, p2) = (nodes[e[0]], nodes[e[1]], nodes[e[2]]);
        area += 0.5 * ((p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y));
    }
    assert!(
        rel(area, props.area) < 1e-9,
        "mesh area {} vs {}",
        area,
        props.area
    );
    assert!(sol.shear_center.x.abs() < 1e-3 && sol.shear_center.y.abs() < 1e-3);
    // EN 10219-2 closed-section formula (approximate): It ≈ 1.80e-5 m⁴.
    let (bb, hh, t, rc) = (0.1f64, 0.2f64, 0.008f64, 0.008f64);
    let k4 = 4.0 - std::f64::consts::PI;
    let hm = 2.0 * ((bb - t) + (hh - t)) - 2.0 * rc * k4;
    let ah = (bb - t) * (hh - t) - rc * rc * k4;
    let k = 2.0 * t * ah / hm;
    let it = t.powi(3) * hm / 3.0 + 2.0 * k * ah;
    eprintln!(
        "{}: sol.j={:.6e} ref={:.6e} rel={:.2e}",
        module_path!(),
        sol.j,
        it,
        rel(sol.j, it)
    );
    assert!(rel(sol.j, it) < 2e-2, "J={} vs {}", sol.j, it);
}

#[test]
fn pinned_exact_solver_is_used_for_multicell_box() {
    // 3-cell box girder: the exact pinned solve must be accepted (no
    // regularized fallback) and J must be positive and finite.
    let poly = |v: &[(f64, f64)]| Polygon::new(v.iter().map(|&(x, y)| Point::new(x, y)).collect());
    let outer = poly(&[
        (-5.0, 0.0),
        (5.0, 0.0),
        (5.0, 2.0),
        (8.0, 2.3),
        (8.0, 2.5),
        (-8.0, 2.5),
        (-8.0, 2.3),
        (-5.0, 2.0),
    ]);
    let holes = [(-4.55, -1.892), (-1.442, 1.442), (1.892, 4.55)]
        .iter()
        .map(|&(a, b)| poly(&[(a, 0.25), (b, 0.25), (b, 2.22), (a, 2.22)]))
        .collect();
    let sec = Section::new(outer, holes);
    let props = SectionProperties::from_section(&sec);
    let sol = compute_fem_warping_solution(&sec, &props, 0.3, MeshControl::Normal).unwrap();
    assert!(sol.used_exact_solver);
    assert!(sol.exact_residual <= 1e-6);
    assert!(sol.j.is_finite() && sol.j > 0.0);
    // Symmetric about x = 0: shear centre on the axis (mesh asymmetry only).
    assert!(
        sol.shear_center.x.abs() < 0.02,
        "sc.x={}",
        sol.shear_center.x
    );
}
