//! Connector elements inside the 3-D frame solver: two-node elastic links and
//! grounded springs assembled alongside the frame members.
//!
//! Every expectation is an independent analytical reference (series-stiffness
//! results), not a re-derivation of the implementation.

#![allow(non_snake_case)]

use structural_analysis::{Dof3D, FemError, FrameModel3D, FrameSection3D, SpringStiffness};

/// Section: `E = 200 GPa`, `A = 1e-3 m²` (so `EA = 2e8 N`).
fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 1e-6, 2e-6, 3e-6).unwrap()
}

/// A bar from node 0 at the origin to node 1 at `(L, 0, 0)`, with node 0 fully
/// fixed.  Returns the model plus the free node index.
fn fixed_bar(L: f64) -> (FrameModel3D, usize) {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(L, 0.0, 0.0).unwrap();
    m.add_member(a, b, section(), [0.0, 0.0, 1.0]).unwrap();
    m.fix_node(a).unwrap();
    (m, b)
}

/// A bar with a parallel **axial spring** from the free node to a third,
/// grounded node.  The two axial path stiffnesses add in series.
#[test]
fn axial_spring_in_series_with_a_bar() {
    let (mut m, b) = fixed_bar(1.0);
    let c = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.fix_node(c).unwrap();
    let k_s = 3.0e8;
    m.add_spring(b, c, SpringStiffness::axial(k_s), [0.0, 0.0, 1.0])
        .unwrap();
    let p = 1.0e6;
    m.add_nodal_load(b, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();

    // Series: k_bar = EA/L = 2e8, total = k_bar + k_s = 5e8.
    let k_bar = 2.0e8;
    let u_expected = p / (k_bar + k_s);
    assert!((r.displacements[b * 6] - u_expected).abs() < 1e-9);

    // Spring axial force magnitude is k_s · u.
    assert!((r.spring_forces[0][0].abs() - k_s * u_expected).abs() < 1e-3);

    // Force equilibrium: the fixed-node reactions carry the whole load.
    let total_ux = r.reactions[0] + r.reactions[c * 6] + p;
    assert!(total_ux.abs() < 1e-3, "unbalanced axial force {total_ux}");
}

/// A **grounded spring** on the free node adds to the bar's axial stiffness.
#[test]
fn grounded_spring_adds_to_axial_stiffness() {
    let (mut m, b) = fixed_bar(1.0);
    let k_g = 3.0e8;
    m.add_ground_spring(b, 0, k_g).unwrap();
    let p = 1.0e6;
    m.add_nodal_load(b, p, 0.0, 0.0, 0.0, 0.0, 0.0).unwrap();

    let r = m.solve().unwrap();

    let k_bar = 2.0e8;
    let u_expected = p / (k_bar + k_g);
    assert!((r.displacements[b * 6] - u_expected).abs() < 1e-9);
    // Grounded-spring force is `−k·u`.
    assert!((r.ground_spring_forces[0] + k_g * u_expected).abs() < 1e-3);
    // The bar's share is `k_bar · u`, leaving the spring the remainder.
    assert!((r.reactions[0] + k_bar * u_expected).abs() < 1e-3);
}

/// A spring does not change the member end forces of an otherwise unloaded
/// member — it only adds stiffness to the system.
#[test]
fn spring_only_adds_stiffness() {
    let (mut m, b) = fixed_bar(1.0);
    let c = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.fix_node(c).unwrap();
    m.add_spring(b, c, SpringStiffness::axial(1.0e9), [0.0, 0.0, 1.0])
        .unwrap();
    let r = m.solve().unwrap();
    // No load: everything is zero.
    assert!(r.displacements.iter().all(|v| v.abs() < 1e-12));
    assert!(r.spring_forces[0].iter().all(|v| v.abs() < 1e-9));
}

/// Validation: distinct nodes, finite non-negative stiffness, a non-zero
/// component, and a valid orientation reference.
#[test]
fn spring_validation_rejects_bad_input() {
    let (mut m, b) = fixed_bar(1.0);
    let c = m.add_node(2.0, 0.0, 0.0).unwrap();

    // Same node twice.
    assert!(matches!(
        m.add_spring(b, b, SpringStiffness::axial(1.0), [0.0, 0.0, 1.0]),
        Err(FemError::InvalidModel(_))
    ));
    // Out of range.
    assert!(matches!(
        m.add_spring(b, 99, SpringStiffness::axial(1.0), [0.0, 0.0, 1.0]),
        Err(FemError::InvalidNode(_))
    ));
    // All-zero stiffness.
    assert!(matches!(
        m.add_spring(b, c, SpringStiffness::default(), [0.0, 0.0, 1.0]),
        Err(FemError::InvalidInput(_))
    ));
    // Negative component.
    let bad = SpringStiffness {
        axial: -1.0,
        ..Default::default()
    };
    assert!(matches!(
        m.add_spring(b, c, bad, [0.0, 0.0, 1.0]),
        Err(FemError::InvalidInput(_))
    ));
    // Grounded spring: bad DOF and bad stiffness.
    assert!(matches!(
        m.add_ground_spring(b, 6, 1.0),
        Err(FemError::InvalidInput(_))
    ));
    assert!(matches!(
        m.add_ground_spring(b, 0, -1.0),
        Err(FemError::InvalidInput(_))
    ));
    // Valid ones still succeed.
    assert!(
        m.add_spring(b, c, SpringStiffness::axial(1.0), [0.0, 0.0, 1.0])
            .is_ok()
    );
    assert!(m.add_ground_spring(b, 0, 1.0).is_ok());
    assert_eq!(m.n_springs(), 1);
    assert_eq!(m.n_ground_springs(), 1);
}

/// A spring whose reference vector is parallel to its axis is rejected at the
/// solver boundary (as well as at construction time).
#[test]
fn solver_rejects_parallel_spring_ref() {
    let (mut m, b) = fixed_bar(1.0);
    let c = m.add_node(2.0, 0.0, 0.0).unwrap();
    m.fix_node(c).unwrap();
    // ref = X, spring axis = X  →  parallel.
    m.add_spring(b, c, SpringStiffness::axial(1.0e8), [1.0, 0.0, 0.0])
        .unwrap();
    assert!(matches!(m.solve(), Err(FemError::InvalidInput(_))));
}
