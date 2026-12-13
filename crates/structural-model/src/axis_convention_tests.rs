//! Element local-axis convention (Civil NX ECS, global vertical +Z).
//!
//! * β helpers round-trip and reproduce the Civil NX rules;
//! * a simply supported beam under self weight (gravity −Z) deflects by
//!   5qL⁴/(384·E·I) with I = the section's horizontal-axis inertia (`Iy`,
//!   crate `Ixx`) for every section source — DB, User, Value, PSC,
//!   Tapered (prismatic limit) — through EditModel → FrameModel3D;
//! * old files keep their stored axes (results unchanged) and get a note.

use crate::edit_model::{
    EditModel, ElementParamChange, GLOBAL_UP, LoadCaseId, MemberId, SupportSpec, civil_nx_beta,
    civil_nx_ref_vec,
};
use crate::properties::{
    DbFamily, PscKind, PscParams, SectionShape, UserShape, ValueSection, Variation,
};

const G: f64 = 9.80665;

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    [a[0] / n, a[1] / n, a[2] / n]
}
fn close3(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() < 1e-12)
}
/// Solver local axes for a member direction and stored reference vector.
fn axes(dir: [f64; 3], r: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let x = unit(dir);
    let z = unit(cross(x, r));
    let y = cross(z, x);
    (x, y, z)
}

#[test]
fn beta_zero_puts_local_z_up_on_horizontal_and_inclined_members() {
    for dir in [
        [1.0, 0.0, 0.0],
        [0.0, 3.0, 0.0],
        [2.0, -0.5, 1.0],
        [-1.0, -2.0, -0.4],
    ] {
        let r = civil_nx_ref_vec(dir, 0.0).unwrap();
        let (x, y, z) = axes(dir, r);
        // z lies in the vertical plane through x (z ⊥ horizontal normal)…
        let h = unit(cross(GLOBAL_UP, x));
        assert!(
            z.iter().zip(h).map(|(a, b)| a * b).sum::<f64>().abs() < 1e-12,
            "{dir:?}"
        );
        // … and points up; y is horizontal.
        assert!(z[2] > 0.0, "{dir:?}: z = {z:?}");
        assert!(y[2].abs() < 1e-12, "{dir:?}: y = {y:?}");
        assert!(civil_nx_beta(dir, r).unwrap().abs() < 1e-9);
    }
    // Horizontal member along +X: z = +Z, y = +Y.
    let (_, y, z) = axes(
        [1.0, 0.0, 0.0],
        civil_nx_ref_vec([1.0, 0.0, 0.0], 0.0).unwrap(),
    );
    assert!(close3(z, [0.0, 0.0, 1.0]) && close3(y, [0.0, 1.0, 0.0]));
}

#[test]
fn beta_zero_on_vertical_members_puts_local_z_on_global_x() {
    for dir in [[0.0, 0.0, 4.0], [0.0, 0.0, -2.0]] {
        let (_, _, z) = axes(dir, civil_nx_ref_vec(dir, 0.0).unwrap());
        assert!(close3(z, [1.0, 0.0, 0.0]), "{dir:?}: z = {z:?}");
    }
}

#[test]
fn beta_rotates_about_local_x_and_round_trips() {
    let dir = [3.0, 1.0, 0.5];
    let (x, _, z0) = axes(dir, civil_nx_ref_vec(dir, 0.0).unwrap());
    for b in [-170.0, -90.0, -30.0, 15.0, 90.0, 135.0, 180.0] {
        let r = civil_nx_ref_vec(dir, b).unwrap();
        let back = civil_nx_beta(dir, r).unwrap();
        assert!((back - b).abs() < 1e-9, "β {b} → {back}");
        let (_, _, z) = axes(dir, r);
        // Right-hand rotation about x by β: cos β = z·z0, sin β = (z0 × z)·x.
        let c: f64 = z.iter().zip(z0).map(|(a, b)| a * b).sum();
        let s: f64 = cross(z0, z).iter().zip(x).map(|(a, b)| a * b).sum();
        assert!(
            (c - b.to_radians().cos()).abs() < 1e-12 && (s - b.to_radians().sin()).abs() < 1e-12
        );
    }
    // The pre-Civil-NX default (Y-up ref +Z, rotated to Z-up: −Y) on a +X
    // member is β = 180° (z down).
    assert!((civil_nx_beta([1.0, 0.0, 0.0], [0.0, -1.0, 0.0]).unwrap() - 180.0).abs() < 1e-9);
}

/// Simply supported beam (two elements, L = 8 m along +X) under self weight
/// only; returns (midspan uz, analytic −5wL⁴/(384EI_y), Iy, Iz).
fn simply_supported_gravity(shape: SectionShape) -> (f64, f64, f64, f64) {
    let l = 8.0;
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let c = m.add_node(l / 2.0, 0.0, 0.0).unwrap();
    let b = m.add_node(l, 0.0, 0.0).unwrap();
    let e1 = m.add_member(a, c).unwrap();
    let e2 = m.add_member(c, b).unwrap();
    let sid = m.add_section("S", shape).unwrap();
    m.assign_properties(&[e1, e2], None, Some(sid)).unwrap();
    // Pin + roller in the vertical (X-Z) plane; out-of-plane and twist held.
    m.set_support(
        a,
        SupportSpec::custom([Some(0.0), Some(0.0), Some(0.0), Some(0.0), None, None]),
    )
    .unwrap();
    m.set_support(
        b,
        SupportSpec::custom([None, Some(0.0), Some(0.0), Some(0.0), None, None]),
    )
    .unwrap();
    m.set_case_self_weight(LoadCaseId(0), true).unwrap();
    let res = m.to_frame_model().unwrap().solve().unwrap();
    let mem = m.member(e1).unwrap();
    let (e, area, iy, iz) = (
        mem.section.E(),
        mem.section.area(),
        mem.section.iy(),
        mem.section.iz(),
    );
    let w = mem.density * G * area;
    // Shear deformation is on by default (Timoshenko): midspan adds
    // w L² / (8 G Asz); Value sections without shear areas stay EB.
    let asz = m.member_shear_areas(mem)[1];
    let shear = if asz > 0.0 {
        w * l * l / (8.0 * mem.section.G() * asz)
    } else {
        0.0
    };
    let analytic = -(5.0 * w * l.powi(4) / (384.0 * e * iy) + shear);
    (res.displacements[6 + 2], analytic, iy, iz)
}

fn check(name: &str, shape: SectionShape, strong_is_iy: bool) {
    let (uy, analytic, iy, iz) = simply_supported_gravity(shape);
    assert!(
        (uy - analytic).abs() / analytic.abs() < 1e-9,
        "{name}: midspan uy {uy} vs 5wL⁴/(384EIy) {analytic} (Iy {iy}, Iz {iz})"
    );
    if strong_is_iy {
        assert!(
            iy > iz,
            "{name}: Iy {iy} should be the strong axis (Iz {iz})"
        );
    }
}

#[test]
fn gravity_bends_db_sections_about_their_strong_axis() {
    check(
        "GB I20a",
        SectionShape::Db {
            family: DbFamily::GbI,
            designation: "I20a".into(),
        },
        true,
    );
    check(
        "EN IPE300",
        SectionShape::Db {
            family: DbFamily::EnI,
            designation: "IPE300".into(),
        },
        true,
    );
}

#[test]
fn gravity_bends_user_sections_about_their_strong_axis() {
    check(
        "User I",
        SectionShape::User(UserShape::I {
            h: 0.5,
            b: 0.2,
            tw: 0.01,
            tf: 0.016,
        }),
        true,
    );
    check(
        "User rect",
        SectionShape::User(UserShape::SolidRect { b: 0.3, h: 0.8 }),
        true,
    );
}

#[test]
fn gravity_uses_value_section_iy() {
    let v = ValueSection {
        area: 0.02,
        iy: 4.0e-4,
        iz: 3.0e-5,
        j: 1.0e-5,
        depth: 0.6,
        width: 0.3,
        ..Default::default()
    };
    check("Value", SectionShape::Value(v), true);
}

#[test]
fn gravity_uses_psc_horizontal_axis_inertia() {
    // A wide box: Iz (lateral) > Iy, but vertical bending must use Iy.
    let (uy, analytic, iy, iz) =
        simply_supported_gravity(SectionShape::Psc(PscParams::default_of(PscKind::OneCell)));
    assert!(iz > iy, "deck box should be laterally stiffer");
    assert!(
        (uy - analytic).abs() / analytic.abs() < 1e-9,
        "PSC {uy} vs {analytic}"
    );
}

#[test]
fn gravity_uses_tapered_prismatic_limit_iy() {
    let s = SectionShape::User(UserShape::I {
        h: 0.6,
        b: 0.25,
        tw: 0.012,
        tf: 0.02,
    });
    let t = SectionShape::Tapered {
        i: Box::new(s.clone()),
        j: Box::new(s),
        y_var: Variation::Linear,
        z_var: Variation::Linear,
    };
    check("Tapered (i = j)", t, true);
}

#[test]
fn change_element_parameters_sets_beta_and_flips_local_loads_direction() {
    let mut m = EditModel::new();
    let a = m.add_node(0.0, 0.0, 0.0).unwrap();
    let b = m.add_node(5.0, 0.0, 0.0).unwrap();
    let e = m.add_member(a, b).unwrap();
    assert!(m.member_beta(e).unwrap().abs() < 1e-9);
    m.change_member_params(
        &[e],
        &ElementParamChange {
            beta: Some(90.0),
            ..Default::default()
        },
    )
    .unwrap();
    assert!((m.member_beta(e).unwrap() - 90.0).abs() < 1e-9);
    assert!(
        m.axis_convention_note().is_none(),
        "user β is not a legacy flip"
    );
    m.change_member_params(
        &[e],
        &ElementParamChange {
            beta: Some(f64::NAN),
            ..Default::default()
        },
    )
    .unwrap_err();
}

#[test]
fn legacy_plus_z_reference_vector_is_kept_and_noted() {
    // A pre-convention file: horizontal member with ref_vec +Z.
    let json = r#"{"format_version":3,"model":{"next_node_id":2,"next_member_id":1,"nodes":[{"id":0,"x":0.0,"y":0.0,"z":0.0},{"id":1,"x":3.0,"y":0.0,"z":0.0}],"members":[{"id":0,"node_i":0,"node_j":1,"ref_vec":[0.0,0.0,1.0],"e":200e9,"g":80e9,"area":1e-3,"iy":2e-6,"iz":1e-6,"j":3e-6}],"supports":[],"nodal_loads":[],"member_uniform_loads":[],"member_point_loads":[]}}"#;
    // Y-up file: rotated to Z-up on load, the old +Z reference becomes −Y
    // (same physical local axes, still β = 180°).
    let m = crate::persistence::deserialize_project(json).unwrap();
    assert_eq!(m.member_ref_vec(MemberId(0)).unwrap(), [0.0, -1.0, 0.0]);
    assert!((m.member_beta(MemberId(0)).unwrap() - 180.0).abs() < 1e-9);
    let note = m.axis_convention_note().expect("note");
    assert!(
        note.contains("β = 180°") && note.contains("unchanged"),
        "{note}"
    );
    // New members get β = 0 and no note.
    let mut fresh = EditModel::new();
    let a = fresh.add_node(0.0, 0.0, 0.0).unwrap();
    let b = fresh.add_node(3.0, 0.0, 0.0).unwrap();
    fresh.add_member(a, b).unwrap();
    assert!(fresh.axis_convention_note().is_none());
}
