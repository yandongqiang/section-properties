//! Timing of `civil::shapes::refine_fem` (J, Iw, shear centre, FEM shear
//! areas) on the GUI library shapes, against the closed-form / estimate
//! values of `compute()`.
//!
//! `cargo run --release -p section-properties --example refine_fem_timing`

use section_properties::civil::shapes::{
    DbFamily, PscKind, PscParams, SectionShape, UserShape, compute, refine_fem, shear_area_estimate,
};
use std::time::Instant;

fn main() {
    let mut three = PscParams::default_of(PscKind::NCell);
    three.cells = 3;
    let cases: Vec<(&str, SectionShape)> = vec![
        (
            "IPE300 (EN, Db)",
            SectionShape::Db {
                family: DbFamily::EnI,
                designation: "IPE300".into(),
            },
        ),
        (
            "HEB300 (EN, Db)",
            SectionShape::Db {
                family: DbFamily::EnI,
                designation: "HEB300".into(),
            },
        ),
        (
            "RHS 300x200x10 (User box)",
            SectionShape::User(UserShape::Box {
                b: 0.2,
                h: 0.3,
                tw: 0.01,
                tf: 0.01,
            }),
        ),
        (
            "PSC 1-cell box (default)",
            SectionShape::Psc(PscParams::default_of(PscKind::OneCell)),
        ),
        (
            "PSC 2-cell box (default)",
            SectionShape::Psc(PscParams::default_of(PscKind::TwoCell)),
        ),
        ("PSC 3-cell box", SectionShape::Psc(three)),
        (
            "PSC T (default)",
            SectionShape::Psc(PscParams::default_of(PscKind::T)),
        ),
        (
            "Rect 0.6x1.5",
            SectionShape::User(UserShape::SolidRect { b: 0.6, h: 1.5 }),
        ),
    ];
    println!(
        "| shape | time s | J closed | J FEM | Iw m^6 | sc y,z m | Asy est | Asz est | Asy FEM | Asz FEM |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|");
    for (name, s) in cases {
        let v = compute(&s).unwrap();
        let est = shear_area_estimate(&s)
            .map(|e| [e.0, e.1])
            .unwrap_or([0.0, 0.0]);
        let t = Instant::now();
        let r = refine_fem(&s, 0.3);
        let dt = t.elapsed().as_secs_f64();
        match r {
            Ok(f) => println!(
                "| {name} | {dt:.3} | {:.4e} | {:.4e} | {:.4e} | {:.4}, {:.4} | {:.4e} | {:.4e} | {:.4e} | {:.4e} |",
                v.j, f.j, f.iw, f.sc_y, f.sc_z, est[0], est[1], f.asy, f.asz
            ),
            Err(e) => println!("| {name} | {dt:.3} | error: {e} |"),
        }
    }
}
