//! Contour field tests: nodal smoothing of continuum/shell element results.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    ContourField, PlaneKind, PlaneMaterial, PlaneModel, PlateMaterial, PlateModel, ShellMaterial,
    ShellModel, SolidMaterial, SolidModel, plane_displacement_field, plane_von_mises_field,
    plate_deflection_field, plate_moment_field, shell_von_mises_field, solid_von_mises_field,
};

// ---------------------------------------------------------------------------
// ContourField unit behaviour
// ---------------------------------------------------------------------------

#[test]
fn from_values_range_levels_and_bands() {
    let f = ContourField::from_values(vec![1.0, 2.0, 3.0, 4.0]);
    assert_eq!(f.n_nodes(), 4);
    assert_eq!(f.min(), Some(1.0));
    assert_eq!(f.max(), Some(4.0));
    assert_eq!(f.range(), Some((1.0, 4.0)));
    assert_eq!(f.levels(3), vec![1.0, 2.0, 3.0, 4.0]);

    assert_eq!(f.band_index(0, 4), Some(0));
    assert_eq!(f.band_index(1, 4), Some(1));
    assert_eq!(f.band_index(3, 4), Some(3));
}

#[test]
fn uniform_and_empty_fields() {
    let u = ContourField::from_values(vec![5.0, 5.0, 5.0]);
    assert_eq!(u.levels(4), vec![5.0]);
    assert_eq!(u.band_index(1, 4), Some(0));

    let e = ContourField::new(3);
    assert_eq!(e.n_nodes(), 3);
    assert_eq!(e.min(), None);
    assert_eq!(e.max(), None);
    assert!(e.levels(4).is_empty());
    assert_eq!(e.band_index(0, 4), None);
    assert!(!e.is_populated(0));
}

// ---------------------------------------------------------------------------
// Plane model
// ---------------------------------------------------------------------------

fn two_quad_plane() -> (PlaneModel, structural_analysis::PlaneAnalysisResult) {
    let mut m = PlaneModel::new();
    let n = [
        m.add_node(0.0, 0.0).unwrap(),
        m.add_node(1.0, 0.0).unwrap(),
        m.add_node(2.0, 0.0).unwrap(),
        m.add_node(0.0, 1.0).unwrap(),
        m.add_node(1.0, 1.0).unwrap(),
        m.add_node(2.0, 1.0).unwrap(),
    ];
    let mat = PlaneMaterial::new(200e9, 0.3).unwrap();
    m.add_quad4([n[0], n[1], n[4], n[3]], mat, 0.1, PlaneKind::Stress)
        .unwrap();
    m.add_quad4([n[1], n[2], n[5], n[4]], mat, 0.1, PlaneKind::Stress)
        .unwrap();

    for &b in &[n[0], n[1], n[2]] {
        m.fix(b, [true, true]).unwrap();
    }
    for &t in &[n[3], n[4], n[5]] {
        m.nodal_load(t, 0.0, -1000.0).unwrap();
    }
    let r = m.solve().unwrap();
    (m, r)
}

#[test]
fn plane_von_mises_uses_only_contributions() {
    let (m, r) = two_quad_plane();
    let field = plane_von_mises_field(&m, &r);

    assert_eq!(field.n_nodes(), 6);
    for node in 0..6 {
        assert!(field.is_populated(node));
    }

    // Corner node 0 belongs only to element A (nodes [0,1,4,3], local 0).
    let expect0 = r.element_stresses[0].nodes[0].von_mises();
    assert_eq!(field.count(0), 1);
    assert!((field.value(0).unwrap() - expect0).abs() < 1e-12);

    // Interior node 4 is shared by both elements: value is the average.
    let a = r.element_stresses[0].nodes[2].von_mises(); // element A local 2
    let b = r.element_stresses[1].nodes[3].von_mises(); // element B local 3
    assert_eq!(field.count(4), 2);
    assert!((field.value(4).unwrap() - 0.5 * (a + b)).abs() < 1e-12);

    let (lo, hi) = field.range().unwrap();
    assert!(hi >= lo && hi > 0.0);
}

#[test]
fn plane_displacement_field_is_nonnegative_magnitude() {
    let (m, r) = two_quad_plane();
    let field = plane_displacement_field(&m, &r);
    assert_eq!(field.n_nodes(), 6);
    let (lo, hi) = field.range().unwrap();
    assert!(lo >= 0.0);
    assert!(hi > 0.0);
    // Fixed base nodes have zero displacement.
    assert!(field.value(0).unwrap().abs() < 1e-12);
}

// ---------------------------------------------------------------------------
// Solid model
// ---------------------------------------------------------------------------

#[test]
fn solid_von_mises_single_element_matches_samples() {
    let mut m = SolidModel::new();
    let coords = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    for c in coords {
        m.add_node(c[0], c[1], c[2]).unwrap();
    }
    m.add_hex8(
        [0, 1, 2, 3, 4, 5, 6, 7],
        SolidMaterial::new(200e9, 0.3).unwrap(),
    )
    .unwrap();
    // Restrain the x = 0 face in x; pin node 0 fully and node 4 laterally to
    // remove the remaining rigid modes.
    for &n in &[0, 3, 4, 7] {
        m.fix(n, [true, false, false]).unwrap();
    }
    m.fix(0, [false, true, true]).unwrap();
    m.fix(4, [false, true, false]).unwrap();
    // Uniform traction over the x = 1 face (nodes 1, 2, 5, 6), inward.
    for &n in &[1, 2, 5, 6] {
        m.nodal_load(n, -1000.0, 0.0, 0.0).unwrap();
    }
    let r = m.solve().unwrap();

    let field = solid_von_mises_field(&m, &r);
    assert_eq!(field.n_nodes(), 8);
    for node in 0..8 {
        assert_eq!(field.count(node), 1);
        let expect = r.element_stresses[0].nodes[node].von_mises();
        assert!((field.value(node).unwrap() - expect).abs() < 1e-12);
    }
    assert!(field.max().unwrap() > 0.0);
}

// ---------------------------------------------------------------------------
// Plate & shell models
// ---------------------------------------------------------------------------

#[test]
fn plate_moment_field_smoke() {
    let mut m = PlateModel::new();
    let n = [
        m.add_node(0.0, 0.0).unwrap(),
        m.add_node(1.0, 0.0).unwrap(),
        m.add_node(1.0, 1.0).unwrap(),
        m.add_node(0.0, 1.0).unwrap(),
    ];
    m.add_quad4(n, PlateMaterial::new(200e9, 0.3).unwrap(), 0.1)
        .unwrap();
    for &c in &[n[0], n[1], n[3]] {
        m.fix(c, [true, true, true]).unwrap();
    }
    m.nodal_load(n[2], -1000.0, 0.0, 0.0).unwrap();
    let r = m.solve().unwrap();

    let field = plate_moment_field(&m, &r);
    assert_eq!(field.n_nodes(), 4);
    assert!(field.max().unwrap() > 0.0);

    let defl = plate_deflection_field(&m, &r);
    assert!(defl.max().unwrap() > 0.0);
}

#[test]
fn shell_von_mises_field_smoke() {
    let mut m = ShellModel::new();
    let n = [
        m.add_node(0.0, 0.0, 0.0).unwrap(),
        m.add_node(1.0, 0.0, 0.0).unwrap(),
        m.add_node(1.0, 1.0, 0.0).unwrap(),
        m.add_node(0.0, 1.0, 0.0).unwrap(),
    ];
    m.add_quad4(n, ShellMaterial::new(200e9, 0.3).unwrap(), 0.1)
        .unwrap();
    for &c in &[n[0], n[1], n[3]] {
        m.fix(c, [true; 6]).unwrap();
    }
    m.nodal_load(n[2], [0.0, 0.0, -1000.0, 0.0, 0.0, 0.0])
        .unwrap();
    let r = m.solve().unwrap();

    let field = shell_von_mises_field(&m, &r);
    assert_eq!(field.n_nodes(), 4);
    let (lo, hi) = field.range().unwrap();
    assert!(hi >= lo && lo >= 0.0);
}
