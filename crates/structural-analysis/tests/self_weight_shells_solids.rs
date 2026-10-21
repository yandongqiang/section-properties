//! Self weight for **shells and solids** (stage: body loads along gravity).
//!
//! Seven gates:
//!
//! 1. `shell_self_weight_is_vertical_not_normal` — a vertical wall (normal
//!    horizontal) under self weight is pushed **down**, not sideways.  This is
//!    the gate that fails if a pressure load is reused for self weight.
//! 2. `shell_self_weight_magnitude` — `Σf = ρ·g·t·A` along gravity and the
//!    reactions cancel it.
//! 3. `solid_self_weight_magnitude` — `Σf = ρ·g·V` and the reactions cancel it.
//! 4. `frame_only_self_weight_is_bit_identical` — a frame-only model with
//!    member self weight reproduces, bit for bit, the values captured at HEAD
//!    `bd39877` (before shell/solid body loads existed).
//! 5. `mixed_model_self_weight_totals` — frame + shell + solid total weight is
//!    the sum of the three contributions and the reactions cancel it.
//! 6. `missing_density_is_excluded_and_reported` — an element with no/zero
//!    density adds nothing and the exclusion is returned, never guessed.
//! 7. `prepared_case_matches_direct_with_self_weight` — the pre-factored path
//!    sees shell/solid self weight exactly like a direct solve.

#![allow(clippy::needless_range_loop)]

use structural_analysis::{
    FrameAnalysisResult3D, FrameLoadCase3D, FrameMemberLoad, FrameModel3D, FrameSection3D,
    FrameShellBodyLoad, FrameSolidLoad, SelfWeightStatus, ShellMaterial, SolidMaterial,
};

/// The app's gravity constant (`GRAVITY` in `viewport-poc`), used by the
/// member self-weight path.  Shells and solids must use the same value.
const G: f64 = 9.806_65;
const RHO_STEEL: f64 = 7850.0;
const RHO_CONCRETE: f64 = 2500.0;
const RHO_SOLID: f64 = 2000.0;

fn section() -> FrameSection3D {
    FrameSection3D::new(200e9, 80e9, 1e-3, 2e-6, 1e-6, 3e-6).unwrap()
}

fn shell_material() -> ShellMaterial {
    ShellMaterial::new(30e9, 0.2).unwrap()
}

fn solid_material() -> SolidMaterial {
    SolidMaterial::new(30e9, 0.2).unwrap()
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

/// Resultant of the **applied** loads, recovered from the reactions
/// (`R = K·u − f`, and `Σ K·u = 0` for a supported structure).
fn applied_resultant(r: &FrameAnalysisResult3D) -> [f64; 3] {
    let mut sum = [0.0_f64; 3];
    for i in 0..r.n_nodes {
        for k in 0..3 {
            sum[k] += r.reactions[6 * i + k];
        }
    }
    [-sum[0], -sum[1], -sum[2]]
}

/// A **vertical** wall: 2 m × 2 m in the global X–Y plane, so its normal is
/// ±Z (horizontal) while gravity is −Y (vertical).
fn vertical_wall(thickness: f64) -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let n0 = m.add_node(0.0, 0.0, 0.0).unwrap();
    let n1 = m.add_node(2.0, 0.0, 0.0).unwrap();
    let n2 = m.add_node(2.0, 2.0, 0.0).unwrap();
    let n3 = m.add_node(0.0, 2.0, 0.0).unwrap();
    m.add_shell_quad4([n0, n1, n2, n3], shell_material(), thickness)
        .unwrap();
    for n in [n0, n1, n2, n3] {
        m.fix_node(n).unwrap();
    }
    m
}

/// A unit cube (`Hex8`), bottom face counter-clockwise then the top face.
fn unit_cube() -> (FrameModel3D, [usize; 8]) {
    let mut m = FrameModel3D::new();
    let n = [
        m.add_node(0.0, 0.0, 0.0).unwrap(),
        m.add_node(1.0, 0.0, 0.0).unwrap(),
        m.add_node(1.0, 1.0, 0.0).unwrap(),
        m.add_node(0.0, 1.0, 0.0).unwrap(),
        m.add_node(0.0, 0.0, 1.0).unwrap(),
        m.add_node(1.0, 0.0, 1.0).unwrap(),
        m.add_node(1.0, 1.0, 1.0).unwrap(),
        m.add_node(0.0, 1.0, 1.0).unwrap(),
    ];
    m.add_solid_hex8(n, solid_material()).unwrap();
    for node in n {
        m.pin_node(node).unwrap();
    }
    (m, n)
}

/// `w = ρ·g·A` per unit length as a global −Y line load, resolved into each
/// member's local axes — exactly what the app's direct mapping produces.
fn member_self_weight_loads(m: &FrameModel3D, rho: f64) -> Vec<FrameMemberLoad> {
    let area = section().area();
    let w = rho * G * area;
    let mut loads = Vec::new();
    for idx in 0..m.n_members() {
        let element = m.member(idx).unwrap();
        let ni = m.node(element.node_i()).unwrap();
        let nj = m.node(element.node_j()).unwrap();
        let (x_hat, y_hat, z_hat) = element
            .local_axes((ni.x(), ni.y(), ni.z()), (nj.x(), nj.y(), nj.z()))
            .unwrap();
        let q = [0.0, -w, 0.0];
        let qx = q[0] * x_hat[0] + q[1] * x_hat[1] + q[2] * x_hat[2];
        let qy = q[0] * y_hat[0] + q[1] * y_hat[1] + q[2] * y_hat[2];
        let qz = q[0] * z_hat[0] + q[1] * z_hat[1] + q[2] * z_hat[2];
        if qx != 0.0 {
            loads.push(FrameMemberLoad::UniformAxial {
                member_idx: idx,
                q_x: qx,
            });
        }
        if qy != 0.0 {
            loads.push(FrameMemberLoad::UniformY {
                member_idx: idx,
                q_y: qy,
            });
        }
        if qz != 0.0 {
            loads.push(FrameMemberLoad::UniformZ {
                member_idx: idx,
                q_z: qz,
            });
        }
    }
    loads
}

/// Add the member self-weight loads to a model.
fn add_member_self_weight(m: &mut FrameModel3D, rho: f64) {
    for load in member_self_weight_loads(m, rho) {
        m.add_member_load(load).unwrap();
    }
}

// ---------------------------------------------------------------------------
// 1. Vertical wall: gravity, not the element normal
// ---------------------------------------------------------------------------

#[test]
fn shell_self_weight_is_vertical_not_normal() {
    let t = 0.2;
    let area = 4.0;
    let weight = RHO_CONCRETE * G * t * area;
    let mut m = vertical_wall(t);

    // The normal of this wall is +Z, so a pressure would produce a Z force.
    let status = m
        .add_shell_self_weight(0, Some(RHO_CONCRETE), [0.0, -1.0, 0.0], G, 1.0)
        .unwrap();
    assert_eq!(status, SelfWeightStatus::Applied);

    let r = m.solve().unwrap();
    let f = applied_resultant(&r);
    let normal_component = f[2]; // n = +Z

    println!(
        "vertical wall: Σf = [{:.6e}, {:.6e}, {:.6e}], normal component = {:.3e}, weight = {:.6e}",
        f[0], f[1], f[2], normal_component, weight
    );

    assert!(f[0].abs() <= 1e-12 * weight, "no X force, got {}", f[0]);
    assert!(
        (f[1] + weight).abs() <= 1e-12 * weight,
        "Σf_y must be −ρgtA = {:.6e}, got {:.6e}",
        -weight,
        f[1]
    );
    // The gate: nothing acts along the element normal.
    assert!(
        normal_component.abs() <= 1e-12 * weight,
        "self weight must have no normal component; got {:.3e} (a reused pressure \
         would give {:.3e})",
        normal_component,
        weight
    );
}

// ---------------------------------------------------------------------------
// 2. Shell magnitude and reactions
// ---------------------------------------------------------------------------

#[test]
fn shell_self_weight_magnitude() {
    let t = 0.15;
    let area = 4.0;
    let expected = RHO_CONCRETE * G * t * area;
    let mut m = vertical_wall(t);
    m.add_shell_self_weight(0, Some(RHO_CONCRETE), [0.0, -1.0, 0.0], G, 1.0)
        .unwrap();

    let r = m.solve().unwrap();
    let f = applied_resultant(&r);
    assert!(
        (f[1].abs() - expected).abs() <= 1e-12 * expected,
        "Σf = {:.15e}, expected ρ·g·t·A = {:.15e}",
        f[1].abs(),
        expected
    );

    // Reactions cancel the applied weight exactly (all DOF are fixed, so
    // u = 0 and R = −f).
    let mut reaction = [0.0_f64; 3];
    for i in 0..r.n_nodes {
        for k in 0..3 {
            reaction[k] += r.reactions[6 * i + k];
        }
    }
    for k in 0..3 {
        assert!(
            (reaction[k] + f[k]).abs() <= 1e-12 * expected,
            "reactions must cancel the weight on axis {k}: R = {:.6e}, f = {:.6e}",
            reaction[k],
            f[k]
        );
    }
    println!("shell: Σf = {:.12e} N, expected {:.12e} N", f[1], -expected);
}

// ---------------------------------------------------------------------------
// 3. Solid magnitude and reactions
// ---------------------------------------------------------------------------

#[test]
fn solid_self_weight_magnitude() {
    let expected = RHO_SOLID * G * 1.0; // V = 1 m³
    let (mut m, _) = unit_cube();
    let status = m
        .add_solid_self_weight(0, Some(RHO_SOLID), [0.0, 0.0, -1.0], G, 1.0)
        .unwrap();
    assert_eq!(status, SelfWeightStatus::Applied);

    let r = m.solve().unwrap();
    let f = applied_resultant(&r);
    assert!(
        (f[2].abs() - expected).abs() <= 1e-12 * expected,
        "Σf_z = {:.15e}, expected ρ·g·V = {:.15e}",
        f[2].abs(),
        expected
    );
    assert!(f[0].abs() <= 1e-12 * expected);
    assert!(f[1].abs() <= 1e-12 * expected);

    let mut reaction = [0.0_f64; 3];
    for i in 0..r.n_nodes {
        for k in 0..3 {
            reaction[k] += r.reactions[6 * i + k];
        }
    }
    assert!(
        (reaction[2] + f[2]).abs() <= 1e-12 * expected,
        "reactions must cancel the weight: R_z = {:.6e}, f_z = {:.6e}",
        reaction[2],
        f[2]
    );
    println!("solid: Σf = {:.12e} N, expected {:.12e} N", f[2], -expected);
}

// ---------------------------------------------------------------------------
// 4. Frame-only self weight: bit-identical to HEAD bd39877
// ---------------------------------------------------------------------------

// Captured at HEAD `bd39877`, before this stage, by solving the model built in
// `frame_only_model()` with `f64::to_bits()` printed as hex literals.  They are
// not re-derived values.
const FRAME_U: [u64; 24] = [
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x3e88514b3f00b9d6,
    0xbf555b7b862eed2f,
    0xbf5feca9daec1c92,
    0x3f4924acda4e5d8e,
    0x3f40ecd651752ecc,
    0xbf2da87bc740374c,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
];
const FRAME_R: [u64; 24] = [
    0x0000000000000000,
    0x405cde4a9bcfd4bf,
    0x0000000000000000,
    0xc04cde4a9bcfd4bf,
    0x0000000000000000,
    0x0000000000000000,
    0xc0221e34962e3655,
    0x4074d434b59ee370,
    0x40412a551db8d26c,
    0x4027655b6dc95760,
    0xc0579f2dbf3bae0e,
    0x406f9d75b8c50fe4,
    0x0000000000000000,
    0xbd7a000000000000,
    0x3d82800000000000,
    0xbd2c000000000000,
    0x3d00000000000000,
    0x3d10000000000000,
    0x40221e34962e3656,
    0x4076fb3d896e4f9c,
    0xc0412a551db8d242,
    0xc0734cf97f7246a2,
    0xc038b7bd5aa9a4d3,
    0x403d8e97c9dbfd1e,
];
const FRAME_F: [u64; 36] = [
    0x0000000000000000,
    0x0000000000000000,
    0x405cde4a9bcfd4bf,
    0x0000000000000000,
    0xc04cde4a9bcfd4bf,
    0x0000000000000000,
    0x0000000000000000,
    0x0000000000000000,
    0x405cde4a9bcfd4bf,
    0x0000000000000000,
    0x404cde4a9bcfd4bf,
    0x0000000000000000,
    0xc0221e34962e3655,
    0x40412a551db8d26c,
    0xc06b39441d55dc80,
    0xc04704f3c05d7ee7,
    0x406f9d75b8c50fe4,
    0x40579f2dbf3bae0e,
    0x40221e34962e3655,
    0xc0412a551db8d26c,
    0xc05688e964d3d3a7,
    0x404704f3c05d7ee7,
    0x40030a4744b55d60,
    0x40456af8f86bed94,
    0xc05782cb106d8e28,
    0xc0221e34962e3653,
    0x40356f745b871aa0,
    0x40427b1817ec84c2,
    0xc04704f3c05d7ee7,
    0xc035c7db35f3b0ab,
    0x40744fd812034de9,
    0x40221e34962e3653,
    0xc065eccaf350c67e,
    0xc0427b1817ec84c2,
    0xc0734cf97f7246a2,
    0xc025c3932ac91cb1,
];

/// Column (0,0,0)→(0,0,3), beam →(4,0,3), inclined member →(4,3,1).
fn frame_only_model() -> FrameModel3D {
    let mut m = FrameModel3D::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(0.0, 0.0, 3.0).unwrap();
    let c = m.add_node(4.0, 0.0, 3.0).unwrap();
    let d = m.add_node(4.0, 3.0, 1.0).unwrap();
    m.add_member(a, b, section(), [1.0, 0.0, 0.0]).unwrap();
    m.add_member(b, c, section(), [0.0, 0.0, 1.0]).unwrap();
    m.add_member(c, d, section(), [1.0, 0.0, 0.0]).unwrap();
    m.fix_node(a).unwrap();
    m.fix_node(b).unwrap();
    m.fix_node(d).unwrap();
    add_member_self_weight(&mut m, RHO_STEEL);
    m
}

#[test]
fn frame_only_self_weight_is_bit_identical() {
    let r = frame_only_model().solve().unwrap();

    for (i, (&got, &want)) in bits(&r.displacements)
        .iter()
        .zip(FRAME_U.iter())
        .enumerate()
    {
        assert_eq!(got, want, "displacement bit {i}");
    }
    assert_eq!(r.displacements.len(), FRAME_U.len());
    for (i, (&got, &want)) in bits(&r.reactions).iter().zip(FRAME_R.iter()).enumerate() {
        assert_eq!(got, want, "reaction bit {i}");
    }
    assert_eq!(r.reactions.len(), FRAME_R.len());

    let end_forces: Vec<f64> = r.member_end_forces.iter().flatten().copied().collect();
    for (i, (&got, &want)) in bits(&end_forces).iter().zip(FRAME_F.iter()).enumerate() {
        assert_eq!(got, want, "member end force bit {i}");
    }
    assert_eq!(end_forces.len(), FRAME_F.len());

    // The gate is not vacuous: the model really carries self weight.
    let f = applied_resultant(&r);
    let total_length = 3.0 + 4.0 + (9.0_f64 + 4.0).sqrt();
    let weight = RHO_STEEL * G * section().area() * total_length;
    println!(
        "frame-only: ΣR_y = {:.12e} N, weight = {:.12e} N, bits match HEAD bd39877",
        -f[1], weight
    );
    assert!((f[1].abs() - weight).abs() <= 1e-9 * weight);
}

// ---------------------------------------------------------------------------
// 5. Mixed model totals
// ---------------------------------------------------------------------------

#[test]
fn mixed_model_self_weight_totals() {
    let mut m = FrameModel3D::new();

    // Frame: 3 m cantilever along +X, fixed at the base.
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(3.0, 0.0, 0.0).unwrap();
    m.add_member(a, b, section(), [0.0, 0.0, 1.0]).unwrap();
    m.fix_node(a).unwrap();

    // Shell wall: 2 m × 2 m, thickness 0.2, normal +Z.
    let s0 = m.add_node(10.0, 0.0, 0.0).unwrap();
    let s1 = m.add_node(12.0, 0.0, 0.0).unwrap();
    let s2 = m.add_node(12.0, 2.0, 0.0).unwrap();
    let s3 = m.add_node(10.0, 2.0, 0.0).unwrap();
    m.add_shell_quad4([s0, s1, s2, s3], shell_material(), 0.2)
        .unwrap();
    for n in [s0, s1, s2, s3] {
        m.fix_node(n).unwrap();
    }

    // Solid: unit cube at (20,0,0), pinned bottom face.
    let c = [
        m.add_node(20.0, 0.0, 0.0).unwrap(),
        m.add_node(21.0, 0.0, 0.0).unwrap(),
        m.add_node(21.0, 1.0, 0.0).unwrap(),
        m.add_node(20.0, 1.0, 0.0).unwrap(),
        m.add_node(20.0, 0.0, 1.0).unwrap(),
        m.add_node(21.0, 0.0, 1.0).unwrap(),
        m.add_node(21.0, 1.0, 1.0).unwrap(),
        m.add_node(20.0, 1.0, 1.0).unwrap(),
    ];
    m.add_solid_hex8(c, solid_material()).unwrap();
    for n in c[..4].iter() {
        m.pin_node(*n).unwrap();
    }

    add_member_self_weight(&mut m, RHO_STEEL);
    let gravity = [0.0, -1.0, 0.0];
    assert_eq!(
        m.add_shell_self_weight(0, Some(RHO_CONCRETE), gravity, G, 1.0)
            .unwrap(),
        SelfWeightStatus::Applied
    );
    assert_eq!(
        m.add_solid_self_weight(0, Some(RHO_SOLID), gravity, G, 1.0)
            .unwrap(),
        SelfWeightStatus::Applied
    );

    let frame_weight = RHO_STEEL * section().area() * G * 3.0;
    let wall_weight = RHO_CONCRETE * G * 0.2 * 4.0;
    let cube_weight = RHO_SOLID * G * 1.0;
    let expected = frame_weight + wall_weight + cube_weight;

    let r = m.solve().unwrap();
    let f = applied_resultant(&r);
    println!(
        "mixed: frame {:.6} + wall {:.6} + solid {:.6} = {:.6} N; Σf_y = {:.12e}",
        frame_weight, wall_weight, cube_weight, expected, f[1]
    );
    assert!(
        (f[1].abs() - expected).abs() <= 1e-9 * expected,
        "total weight: got {:.12e}, expected {:.12e}",
        f[1].abs(),
        expected
    );
    assert!(f[0].abs() <= 1e-9 * expected);
    assert!(f[2].abs() <= 1e-9 * expected);

    let mut reaction_y = 0.0;
    for i in 0..r.n_nodes {
        reaction_y += r.reactions[6 * i + 1];
    }
    assert!(
        (reaction_y + f[1]).abs() <= 1e-9 * expected,
        "reactions must cancel the total weight: R_y = {:.12e}, f_y = {:.12e}",
        reaction_y,
        f[1]
    );
}

// ---------------------------------------------------------------------------
// 6. Missing / zero density: excluded and reported
// ---------------------------------------------------------------------------

#[test]
fn missing_density_is_excluded_and_reported() {
    // (a) Shell with zero density: no load, `NoDensity`.
    let mut m = vertical_wall(0.2);
    assert_eq!(
        m.add_shell_self_weight(0, Some(0.0), [0.0, -1.0, 0.0], G, 1.0)
            .unwrap(),
        SelfWeightStatus::NoDensity
    );
    assert!(m.shell_body_loads().is_empty(), "nothing may be added");

    // (b) Missing density (`None`) behaves the same.
    assert_eq!(
        m.add_shell_self_weight(0, None, [0.0, -1.0, 0.0], G, 1.0)
            .unwrap(),
        SelfWeightStatus::NoDensity
    );
    assert!(m.shell_body_loads().is_empty());

    // (c) A *negative* density is a modelling error, not a silent exclusion.
    assert!(
        m.add_shell_self_weight(0, Some(-1.0), [0.0, -1.0, 0.0], G, 1.0)
            .is_err()
    );

    // The excluded element really contributes nothing to the solve.
    let r = m.solve().unwrap();
    assert!(r.reactions.iter().all(|v| v.abs() == 0.0));

    // (d) Solids follow the same rule.
    let (mut m, _) = unit_cube();
    assert_eq!(
        m.add_solid_self_weight(0, Some(0.0), [0.0, 0.0, -1.0], G, 1.0)
            .unwrap(),
        SelfWeightStatus::NoDensity
    );
    assert_eq!(
        m.add_solid_self_weight(0, None, [0.0, 0.0, -1.0], G, 1.0)
            .unwrap(),
        SelfWeightStatus::NoDensity
    );
    assert!(m.solid_loads().is_empty());
    assert!(
        m.add_solid_self_weight(0, Some(f64::NAN), [0.0, 0.0, -1.0], G, 1.0)
            .is_err()
    );
    let r = m.solve().unwrap();
    assert!(r.reactions.iter().all(|v| v.abs() == 0.0));
}

// ---------------------------------------------------------------------------
// 7. Prepared (pre-factored) path == direct solve
// ---------------------------------------------------------------------------

#[test]
fn prepared_case_matches_direct_with_self_weight() {
    let mut m = FrameModel3D::new();

    // Cantilever member with self weight.
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(3.0, 0.0, 0.0).unwrap();
    m.add_member(a, b, section(), [0.0, 0.0, 1.0]).unwrap();
    m.fix_node(a).unwrap();

    // Plate cantilever: left edge fully fixed, right edge free.
    let p0 = m.add_node(0.0, 5.0, 0.0).unwrap();
    let p1 = m.add_node(1.0, 5.0, 0.0).unwrap();
    let p2 = m.add_node(1.0, 6.0, 0.0).unwrap();
    let p3 = m.add_node(0.0, 6.0, 0.0).unwrap();
    m.add_shell_quad4([p0, p1, p2, p3], shell_material(), 0.1)
        .unwrap();
    m.fix_node(p0).unwrap();
    m.fix_node(p3).unwrap();

    // Solid cube, pinned bottom face.
    let c = [
        m.add_node(10.0, 0.0, 0.0).unwrap(),
        m.add_node(11.0, 0.0, 0.0).unwrap(),
        m.add_node(11.0, 1.0, 0.0).unwrap(),
        m.add_node(10.0, 1.0, 0.0).unwrap(),
        m.add_node(10.0, 0.0, 1.0).unwrap(),
        m.add_node(11.0, 0.0, 1.0).unwrap(),
        m.add_node(11.0, 1.0, 1.0).unwrap(),
        m.add_node(10.0, 1.0, 1.0).unwrap(),
    ];
    m.add_solid_hex8(c, solid_material()).unwrap();
    for n in c[..4].iter() {
        m.pin_node(*n).unwrap();
    }

    // The same loads, once on the model (direct solve) and once in a case
    // (prepared solve).
    let gravity = [0.0, -1.0, 0.0];
    let member_loads = member_self_weight_loads(&m, RHO_STEEL);
    for load in member_loads.iter().copied() {
        m.add_member_load(load).unwrap();
    }
    m.add_shell_self_weight(0, Some(RHO_CONCRETE), gravity, G, 1.0)
        .unwrap();
    m.add_solid_self_weight(0, Some(RHO_SOLID), gravity, G, 1.0)
        .unwrap();

    let mut case = FrameLoadCase3D::new("SW");
    for load in member_loads {
        case.add_member_load(load).unwrap();
    }
    case.add_shell_body_load(FrameShellBodyLoad::new(0, gravity, RHO_CONCRETE * G * 0.1).unwrap())
        .unwrap();
    case.add_solid_load(FrameSolidLoad {
        element: 0,
        direction: gravity,
        magnitude: RHO_SOLID * G,
    })
    .unwrap();

    let direct = m.solve().unwrap();
    let prepared = m.prepare().unwrap();
    let cased = prepared.solve_case(&case).unwrap().result;

    let scale = |r: &FrameAnalysisResult3D| -> f64 {
        r.displacements
            .iter()
            .chain(r.reactions.iter())
            .fold(0.0_f64, |acc, v| acc.max(v.abs()))
    };
    let scale = scale(&direct).max(scale(&cased)).max(1.0);

    for (label, a, b) in [
        ("displacements", &direct.displacements, &cased.displacements),
        ("reactions", &direct.reactions, &cased.reactions),
    ] {
        assert_eq!(a.len(), b.len(), "{label} length");
        for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
            assert!(
                (x - y).abs() <= 1e-10 * scale,
                "{label}[{i}]: direct {x:.15e} vs prepared {y:.15e}"
            );
        }
    }
    for (i, (x, y)) in direct
        .member_end_forces
        .iter()
        .flatten()
        .zip(cased.member_end_forces.iter().flatten())
        .enumerate()
    {
        assert!(
            (x - y).abs() <= 1e-10 * scale,
            "member end force {i}: direct {x:.15e} vs prepared {y:.15e}"
        );
    }

    // Non-trivial: the shell and solid really carry weight.
    assert!(direct.displacements.iter().any(|v| v.abs() > 1e-12));
    println!(
        "prepared vs direct: |Δu|max = {:.3e} (scale {:.3e})",
        direct
            .displacements
            .iter()
            .zip(&cased.displacements)
            .fold(0.0_f64, |acc, (a, b)| acc.max((a - b).abs())),
        scale
    );
}
